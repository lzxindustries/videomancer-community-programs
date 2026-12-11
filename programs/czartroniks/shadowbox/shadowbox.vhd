-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Shadowbox v0.1.1 -- Patchbay: the camera rebuilt as a stack of cut-paper sheets in a deep frame.
--
-- The patch:
--   camera luma -> 8-px cell box -> two vertical slews per cell (cell store) -> auto-range (field quantile
--     trackers) -> x camera gain  ----+
--   paper hills (seven drifting ridges + a sun, per cell) -> x (1 - camera) --+-> + torn noise -> two horizontal
--     slews per cell -> linear interpolation to pixels -> comparator bank: N sheets with a soft 1/8-level edge
--   sheets -> running-max shadow line buffer: S(x, y) = blur(M(y - 1))(x + k) - c, M = max(h, S) (one line of
--     M casts every shadow at any length) -> shade ramp, lit cut edge (rows since a rise), keyline
--   sheet colour x (shade, fall-off away from the lamp, fibre grain); Back = a lightbox (each covering sheet
--     dims the lamp: colour from a lamp ramp)
--
--   K1  Sheets   2 .. 8 (stepped)            K2  Lamp     bipolar swing speed of the lamp across the top
--   K3  Soft     shadow edge / penumbra      K4  Paper    eight colour sets (Back: the lamp colour)
--   K5  Smooth   reach of the slews          K6  Camera   camera vs paper hills before the cut
--   S7  Order    Light near / Dark near      S8  Lamp     Front / Back (lightbox)
--   S9  Edge     Cut / Torn                  S10 Keyline  Off / On
--   S11 Source   Video / Osc (a sun and moon over a sea)
--   P12 DEPTH    shadow length 0 .. 24 virtual px per sheet, lit-edge rows, fall-off
--
-- Engine:
--   per field (vblank zone): a microcoded engine (Hardline flute's, as kikuchi) runs shadowbox.py's program:
--     glides, auto-range, gains, slew coefficients, lamp phase / angle / tan / 1 / cos, shade gain, fall-off
--     plane, hill drift, disc paths; OUT latches each result into its fabric constant.
--   per cell (8 clocks, source timing): one shared slew unit (difference x 4-bit mantissa >> shift: two
--     vertical, two horizontal slews), one nibble-serial 13 x 12 multiplier (camera and hills gains); the hills
--     unit reads seven ridge profiles + the sea swell from the ROM and squares the disc distances.
--   per pixel (generated timing): sheet cut, shadow kernel + M line buffer (M | lit code | sheet), palette,
--     light, output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 and 13/16) and the blanking
--     gate.  Generated avid; one latency (24); virtual 1080-line coordinates; U register = Cr.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.shadowbox_pkg.all;
use work.all;

architecture shadowbox of program_top is
    constant C_LAT : integer := 24;     -- = processing_delay_clks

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

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- [A] timing / zone / width / generated avid
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ksc  : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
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
    signal s_field_sr : t_bit_shift := (others => '1');
    signal av : std_logic_vector(0 to C_LAT) := (others => '0');

    -- [B] switches and stepped knobs (field latched)
    signal s_order, s_back, s_torn, s_key, s_src : std_logic := '0';
    signal s_n1r, s_n1 : unsigned(2 downto 0) := to_unsigned(7, 3);   -- sheets - 1 (8: the default)
    signal s_setr, s_set : unsigned(2 downto 0) := (others => '0');
    signal c_nmax : unsigned(15 downto 0) := to_unsigned(49151, 16);   -- N * 8192 - 1

    ---------------------------------------------------------------------------
    -- [C] the per-field engine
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
    constant OP_SPC  : std_logic_vector(3 downto 0) := x"F";      -- 0 return, 1 halt
    signal rf_ram : t_c_sb_rfi := C_SB_RFI;
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_q  : std_logic_vector(31 downto 0) := (others => '0');
    signal e_run : std_logic := '0';
    signal e_ph  : unsigned(1 downto 0) := "11";
    signal e_pc, e_lr : unsigned(9 downto 0) := (others => '0');
    signal e_ir  : std_logic_vector(15 downto 0) := x"F001";
    signal e_irf : std_logic_vector(15 downto 0) := x"F001";
    signal x_mul, x_shr, x_halt, x_out, x_st : std_logic := '0';
    signal x_gate, x_subr, x_shift, x_cz : std_logic := '0';
    signal e_acc, e_b : signed(36 downto 0) := (others => '0');
    signal e_cnt : unsigned(4 downto 0) := (others => '0');
    signal e_out : std_logic;
    signal w_in  : signed(17 downto 0);
    signal e_adr : unsigned(8 downto 0) := (others => '0');
    -- ROM port (zone: the engine, active: the hills)
    signal h_a    : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q, r_h_q, r_ex_f : std_logic_vector(15 downto 0) := (others => '0');
    -- auto-range counts (field)
    signal a_flo, a_fhi, a_cnt : std_logic := '0';
    signal a_lo, a_hi, a_n, k_lo, k_hi, k_n : unsigned(17 downto 0) := (others => '0');
    -- the field's constants (OUT targets)
    signal c_lo   : unsigned(15 downto 0) := to_unsigned(0, 16);
    signal c_hi   : unsigned(15 downto 0) := to_unsigned(1024, 16);
    signal c_spf  : unsigned(15 downto 0) := to_unsigned(5120, 16);
    signal c_es   : unsigned(1 downto 0) := (others => '0');
    signal c_gc   : unsigned(11 downto 0) := to_unsigned(307, 12);
    signal c_gh   : unsigned(11 downto 0) := to_unsigned(1344, 12);
    signal c_slw  : unsigned(13 downto 0) := to_unsigned(3533, 14);
    signal c_kr   : signed(15 downto 0) := to_signed(-4096, 16);
    signal c_c13  : unsigned(15 downto 0) := to_unsigned(1209, 16);
    signal c_shd  : unsigned(13 downto 0) := to_unsigned(15288, 14);
    signal c_f64  : unsigned(4 downto 0) := to_unsigned(4, 5);
    signal c_wx   : signed(11 downto 0) := to_signed(7, 12);
    signal c_wy   : signed(11 downto 0) := to_signed(6, 12);
    signal c_w0   : signed(19 downto 0) := to_signed(-1491, 20);
    signal c_hr1  : unsigned(13 downto 0) := to_unsigned(6504, 14);
    signal c_hr2  : unsigned(16 downto 0) := to_unsigned(47906, 17);
    signal c_o1s  : unsigned(15 downto 0) := to_unsigned(9583, 16);    -- hill phases at cell 0 (Q8.8)
    signal c_dos  : unsigned(15 downto 0) := to_unsigned(9485, 16);
    signal c_oss  : unsigned(15 downto 0) := to_unsigned(199, 16);
    signal c_x1, c_x2 : signed(12 downto 0) := (others => '0');
    signal c_y1, c_y2 : signed(12 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [S] source path (source timing): cells, slew unit, multiplier, hills unit, interpolator
    signal s_lin  : unsigned(7 downto 0) := (others => '0');
    signal s_lav  : std_logic := '0';
    signal s_wcol : unsigned(10 downto 0) := (others => '0');
    signal s_lcell : unsigned(7 downto 0) := (others => '0');
    signal cq     : unsigned(2 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal vw, fw : std_logic_vector(1 to 4) := (others => '0');
    signal ci1, ci2 : unsigned(7 downto 0) := (others => '0');
    signal s_fl, s_fln : std_logic := '1';
    signal s_yv, s_yvn : unsigned(19 downto 0) := (others => '0');
    type t_st is array (0 to 255) of std_logic_vector(31 downto 0);
    signal st_ram : t_st := (others => (others => '0'));
    attribute no_rw_check of st_ram : signal is true;
    signal st_q, st_f, st_wd : std_logic_vector(31 downto 0) := (others => '0');
    signal st_ra, st_wa : unsigned(7 downto 0) := (others => '0');
    signal st_we : std_logic := '0';
    -- slew unit
    signal su_d   : signed(16 downto 0) := (others => '0');
    signal su_m, su_m2 : unsigned(3 downto 0) := (others => '0');
    signal su_s, su_s2 : unsigned(2 downto 0) := (others => '0');
    signal su_dm  : signed(20 downto 0) := (others => '0');
    signal su_c   : signed(20 downto 0) := (others => '0');
    signal su_r   : signed(17 downto 0) := (others => '0');
    signal su_x1, su_x2, su_x3 : unsigned(15 downto 0) := (others => '0');
    signal su_o   : unsigned(15 downto 0) := (others => '0');
    signal s_v1n  : unsigned(15 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(15 downto 0) := (others => '0');
    -- camera x, multiplier
    signal s_xl   : signed(17 downto 0) := (others => '0');
    signal s_xc   : unsigned(15 downto 0) := (others => '0');
    signal s_xpp  : unsigned(12 downto 0) := (others => '0');
    signal m_a    : unsigned(12 downto 0) := (others => '0');
    signal m_n    : unsigned(3 downto 0) := (others => '0');
    signal m_j, p_j : unsigned(1 downto 0) := "11";
    signal m_pp   : unsigned(16 downto 0) := (others => '0');
    signal m_acc  : unsigned(24 downto 0) := (others => '0');
    signal s_p2   : unsigned(24 downto 0) := (others => '0');
    signal s_t    : unsigned(15 downto 0) := (others => '0');
    -- tone line: H2' per cell of the source line, read by the next generated line (one line later, unshifted)
    type t_tl is array (0 to 255) of std_logic_vector(15 downto 0);
    signal tl_ram : t_tl := (others => (others => '0'));
    attribute no_rw_check of tl_ram : signal is true;
    signal tl_q, tl_f, tl_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal tl_ra, tl_wa : unsigned(7 downto 0) := (others => '0');
    signal tl_we : std_logic := '0';
    -- first-line store: the field's first source line, shown on the next field's first generated line (which has
    -- no line above it in this field; it showed the previous field's LAST line, a dark rule across the top)
    signal fl_ram : t_tl := (others => (others => '0'));
    attribute no_rw_check of fl_ram : signal is true;
    signal fl_q : std_logic_vector(15 downto 0) := (others => '0');
    signal fl_we : std_logic := '0';
    signal t_q16  : unsigned(15 downto 0) := (others => '0');
    signal t_t8   : signed(19 downto 0) := (others => '0');
    signal t_d    : signed(16 downto 0) := (others => '0');
    signal s_tv   : unsigned(15 downto 0) := (others => '0');
    -- hills unit
    signal h_xc  : unsigned(11 downto 0) := (others => '0');
    signal h_w0, h_w1, h_w2, h_rs : unsigned(15 downto 0) := (others => '0');
    signal h_t1, h_t2, h_t3, h_t4, h_t5, h_t6 : unsigned(2 downto 0) := (others => '0');
    signal h_sa, h_sb : signed(13 downto 0) := (others => '0');
    signal h_s6 : signed(6 downto 0) := (others => '0');
    signal h_by  : signed(12 downto 0) := (others => '0');
    signal h_d   : signed(12 downto 0) := (others => '0');
    signal h_c5  : unsigned(4 downto 0) := (others => '0');
    signal h_cnt : unsigned(6 downto 0) := (others => '0');
    signal h_sea : unsigned(9 downto 0) := (others => '0');
    signal h_tt  : unsigned(9 downto 0) := (others => '0');
    signal h_hd  : signed(10 downto 0) := (others => '0');
    signal h_s8m : unsigned(3 downto 0) := (others => '0');
    signal h_hp  : signed(14 downto 0) := (others => '0');
    signal s_hl  : unsigned(9 downto 0) := (others => '0');
    signal h_dr  : signed(13 downto 0) := (others => '0');
    signal sq_a  : unsigned(7 downto 0) := (others => '0');
    signal sq_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal sq    : unsigned(15 downto 0) := (others => '0');
    signal h_q1, h_q2 : unsigned(15 downto 0) := (others => '0');
    signal h_s1, h_s2 : unsigned(16 downto 0) := (others => '0');
    signal h_s8  : unsigned(3 downto 0) := (others => '0');
    signal h_dm1, h_dm2, h_om, h_osc, s_osch : unsigned(9 downto 0) := (others => '0');
    signal n_in  : unsigned(15 downto 0) := (others => '0');
    signal n_h1, n_h2, n_h3 : unsigned(15 downto 0) := (others => '0');
    signal n_n0  : signed(7 downto 0) := (others => '0');
    signal n_dn  : signed(8 downto 0) := (others => '0');
    signal n_p   : signed(12 downto 0) := (others => '0');
    signal n_8   : signed(7 downto 0) := (others => '0');
    signal n_nu  : unsigned(11 downto 0) := (others => '0');
    signal s_m1  : unsigned(3 downto 0) := to_unsigned(6, 4);     -- N + 1 (sheets), for the torn noise
    signal s_tn1, s_tn2 : signed(13 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [P] pixel path (generated timing)
    signal p_x    : unsigned(11 downto 0) := (others => '0');
    signal o_line : unsigned(10 downto 0) := (others => '0');
    signal ol_first : std_logic := '1';
    signal ol_kd  : signed(15 downto 0) := (others => '0');
    signal ol_c9  : unsigned(11 downto 0) := (others => '0');
    signal ol_wl  : signed(19 downto 0) := (others => '0');
    signal l_kint : signed(3 downto 0) := (others => '0');
    signal l_c9   : unsigned(11 downto 0) := (others => '0');
    signal l_first : std_logic := '1';
    signal o_fw   : signed(19 downto 0) := (others => '0');
    signal o_lfsr : std_logic_vector(15 downto 0) := x"ACE1";
    signal w_x    : unsigned(10 downto 0) := (others => '0');
    type t_mb is array (0 to 2047) of std_logic_vector(15 downto 0);
    signal mb_ram : t_mb := (others => (others => '0'));
    attribute no_rw_check of mb_ram : signal is true;
    signal mb_q, mb_f, mb_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal mb_ra, mb_wa : unsigned(10 downto 0) := (others => '0');
    signal mb_we : std_logic := '0';
    signal pal_ra : unsigned(7 downto 0) := (others => '0');
    signal pal_q, pal_f : std_logic_vector(31 downto 0) := (others => '0');

    signal p1_t   : unsigned(15 downto 0) := (others => '0');
    signal p1_x   : unsigned(11 downto 0) := (others => '0');
    type t_q6 is array (2 to 12) of unsigned(5 downto 0);        -- sheet level & edge fraction
    signal pq : t_q6 := (others => (others => '0'));
    signal oor : std_logic_vector(2 to 4) := (others => '1');
    signal e0, e1, e2 : unsigned(10 downto 0) := (others => '0');
    signal e0c, e1c : std_logic_vector(1 downto 0) := "11";
    signal e0l, e1l : unsigned(2 downto 0) := (others => '0');
    signal e0v, e1v : std_logic := '0';
    signal p6_lap : signed(12 downto 0) := (others => '0');
    signal p6_e1, p7_e1 : unsigned(10 downto 0) := (others => '0');
    type t_c2 is array (6 to 10) of std_logic_vector(1 downto 0);
    signal pcp : t_c2 := (others => "11");
    type t_l3 is array (6 to 9) of unsigned(2 downto 0);
    signal pla : t_l3 := (others => (others => '0'));
    signal pva : std_logic_vector(6 to 9) := (others => '0');
    signal p7_ap1, p7_ap2 : signed(16 downto 0) := (others => '0');
    signal p8_g, p9_g : signed(12 downto 0) := (others => '0');
    signal p9_s   : signed(13 downto 0) := (others => '0');
    signal p10_m  : unsigned(10 downto 0) := (others => '0');
    signal p10_rise, p10_drop, p10_ink : std_logic := '0';
    signal p10_sd : unsigned(8 downto 0) := (others => '0');
    signal p11_code : unsigned(1 downto 0) := "11";
    signal p11_sm : unsigned(12 downto 0) := (others => '0');
    signal p11_ink : std_logic := '0';
    signal p11_lp : unsigned(2 downto 0) := (others => '0');
    signal p12_shade : unsigned(5 downto 0) := (others => '0');
    signal p12_lit, p12_ink, p13_lit, p14_lit, p13_ink : std_logic := '0';
    signal p13_f, p14_f, p15_f, p16_f : unsigned(6 downto 0) := to_unsigned(64, 7);
    signal p15_y  : unsigned(9 downto 0) := (others => '0');
    signal p15_u, p15_v : signed(10 downto 0) := (others => '0');
    signal p16_y1 : unsigned(13 downto 0) := (others => '0');
    signal p16_y2 : unsigned(12 downto 0) := (others => '0');
    signal p16_u, p16_v : signed(15 downto 0) := (others => '0');
    signal p17_y  : unsigned(9 downto 0) := (others => '0');
    signal p17_u, p17_v : signed(11 downto 0) := (others => '0');
    signal p17_tu, p17_tv : unsigned(5 downto 0) := (others => '0');
    signal p18_y, p18_u, p18_v : unsigned(9 downto 0) := (others => '0');
    signal c_y, c_u, c_v : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- [F] output conditioning
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal yd : t_u10(1 to 5) := (others => to_unsigned(64, 10));
    type t_cr is array (0 to 15) of std_logic_vector(15 downto 0);
    signal cring : t_cr := (others => x"8080");
    attribute no_rw_check of cring : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_fa : std_logic_vector(15 downto 0) := x"8080";
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal o_y1, o_y2, o_u2, o_v2, o_y3, o_u3, o_v3 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal o_y4 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal o_u4, o_v4 : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads; fabric copies)
    ---------------------------------------------------------------------------
    -- the engine's tables and the hill profiles in two ROMs: the engine may run past the zone (sims) unharmed
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q <= C_SB_EROM(to_integer(e_adr(7 downto 0)));
            r_h_q  <= C_SB_HROM(to_integer(h_a));
            r_ex_f <= r_h_q;
        end if;
    end process p_rom;

    p_sq : process(clk)
    begin
        if rising_edge(clk) then
            sq_q <= std_logic_vector(C_SB_SQ(to_integer(sq_a)));
        end if;
    end process p_sq;

    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            pal_q <= C_SB_PAL(to_integer(pal_ra));
            pal_f <= pal_q;
        end if;
    end process p_pal;

    p_stram : process(clk)
    begin
        if rising_edge(clk) then
            st_q <= st_ram(to_integer(st_ra));
            if st_we = '1' then st_ram(to_integer(st_wa)) <= st_wd; end if;
        end if;
    end process p_stram;

    p_tlram : process(clk)
    begin
        if rising_edge(clk) then
            tl_q <= tl_ram(to_integer(tl_ra));
            if tl_we = '1' then tl_ram(to_integer(tl_wa)) <= tl_wd; end if;
            fl_q <= fl_ram(to_integer(tl_ra));
            if fl_we = '1' then fl_ram(to_integer(tl_wa)) <= tl_wd; end if;
            if ol_first = '1' then tl_f <= fl_q; else tl_f <= tl_q; end if;
        end if;
    end process p_tlram;

    p_mbram : process(clk)
    begin
        if rising_edge(clk) then
            mb_q <= mb_ram(to_integer(mb_ra));
            if mb_we = '1' then mb_ram(to_integer(mb_wa)) <= mb_wd; end if;
        end if;
    end process p_mbram;

    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= cring(to_integer(s_dr));
            cring(to_integer(s_dp)) <= std_logic_vector(c_u(9 downto 2)) & std_logic_vector(c_v(9 downto 2));
            s_fa <= s_qa;
        end if;
    end process p_cring;

    ---------------------------------------------------------------------------
    -- [A] TIMING, ZONE, WIDTH, SWITCHES, STEPPED KNOBS
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v7 : unsigned(12 downto 0);
        variable vk : unsigned(9 downto 0);
        variable vx : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            vx    := f_vstep_x(s_tid);
            -- real px of shadow offset per real line per unit k, Q8: vy / vx
            case to_integer(vx) is
                when 3      => s_ksc <= to_unsigned(256, 12);
                when 4      => s_ksc <= shift_right(s_ys, 1);
                when others => s_ksc <= s_ys;
            end case;

            -- the vblank zone: no avid for 1023 clocks; it ends with the first avid sample
            if data_in.avid = '1' then
                s_idle <= (others => '0'); s_zone <= '0';
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            else
                s_zone <= '1';
            end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;

            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- K1 Sheets: 7 zones (2 .. 8); K4 Paper: 8 zones.  A new zone is taken only 8 counts inside it,
            -- except at the two ends of the range.
            -- v0.1.1: at program load the firmware writes a labelled default as its label INDEX (0 .. 6), not a
            -- knob position (memory labelled-default-index-trap), so a value under 7 is taken as the index itself.
            vk := unsigned(registers_in(0));
            v7 := shift_left(resize(vk, 13), 3) - resize(vk, 13);
            if vk < 7 then
                s_n1r <= vk(2 downto 0) + 1;
            elsif (v7(9 downto 0) >= 56 and v7(9 downto 0) <= 967) or (v7(12 downto 10) = "000" and v7(9 downto 0) < 56)
               or (v7(12 downto 10) = "110" and v7(9 downto 0) > 967) then
                s_n1r <= v7(12 downto 10) + 1;
            end if;
            vk := unsigned(registers_in(3));
            if (vk(6 downto 0) >= 8 and vk(6 downto 0) <= 119) or (vk(9 downto 7) = "000" and vk(6 downto 0) < 8)
               or (vk(9 downto 7) = "111" and vk(6 downto 0) > 119) then
                s_setr <= vk(9 downto 7);
            end if;

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_order <= registers_in(6)(0);
                s_back  <= registers_in(6)(1);
                s_torn  <= registers_in(6)(2);
                s_key   <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_n1    <= s_n1r;
                s_set   <= s_setr;
                s_xs    <= vx;
            end if;
            c_nmax <= s_n1 & "1111111111111";
            s_m1 <= resize(s_n1, 4) + 1;
            g_wm1 <= s_w - 1;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1);
            end loop;
            av(1 to C_LAT) <= av(0 to C_LAT - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    ---------------------------------------------------------------------------
    -- [C] THE PER-FIELD ENGINE (Hardline flute's, as kikuchi).  Started at every zone start from address 0;
    -- three clocks per micro-op (register-file read, operand, execute), serial multiply (18 steps) and shift.
    -- ACC = 37 bits; MUL = ACC(17:0) x operand(17:0), both signed.  OUT n latches ACC into constant n.
    ---------------------------------------------------------------------------
    with e_irf(3 downto 0) select w_in <=
        signed(resize(s_ys, 18))                        when x"8",
        signed(resize(s_xs, 18))                        when x"9",
        signed(resize(k_lo(17 downto 2), 18))           when x"A",
        resize(signed(r_ex_q), 18)                      when x"B",
        signed(resize(k_hi(17 downto 2), 18))           when x"C",
        signed(resize(k_n(17 downto 2), 18))            when x"D",
        signed(resize(resize(s_n1, 4) + 1, 18))         when x"E",
        signed(resize(s_ksc, 18))                       when x"F",
        signed(resize(unsigned(registers_in(to_integer(unsigned(e_irf(2 downto 0))))), 18)) when others;

    e_out <= '1' when e_run = '1' and e_ph = "10" and x_out = '1' else '0';

    p_eng : process(clk)
        variable v_op  : std_logic_vector(3 downto 0);
        variable v_arg : std_logic_vector(11 downto 0);
        variable v_shift, v_last, v_cond, v_fetch : std_logic;
        variable v_bx  : signed(36 downto 0);
        variable v_t   : signed(37 downto 0);
        variable v_sum : signed(36 downto 0);
    begin
        if rising_edge(clk) then
            v_op := e_irf(15 downto 12);
            v_arg := e_irf(11 downto 0);
            v_fetch := '0';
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
                    when "11" =>
                        v_fetch := '1';
                        e_ph <= "00";
                    when "00" =>
                        e_irf <= e_ir;
                        e_ph <= "01";
                    when "01" =>
                        case v_op is
                            when OP_LD | OP_ADD | OP_SUB => e_b <= resize(signed(rf_q), 37);
                            when OP_LDI | OP_ADDI | OP_SUBI => e_b <= resize(signed(v_arg), 37);
                            when OP_IN   => e_b <= resize(w_in, 37);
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
                        elsif v_op = OP_SHR then e_cnt <= unsigned(v_arg(4 downto 0)) - 1; end if;
                        case v_arg(2 downto 0) is
                            when "000"  => v_cond := e_acc(36);
                            when "001"  => v_cond := s_src;
                            when "010"  => v_cond := s_back;
                            when others => v_cond := '0';
                        end case;
                        v_cond := v_cond xor v_arg(3);
                        if v_op = OP_SKIP and v_cond = '1' then e_pc <= e_pc + 2;
                        elsif v_op = OP_JMP then e_pc <= unsigned(v_arg(9 downto 0));
                        elsif v_op = OP_CALL then e_pc <= unsigned(v_arg(9 downto 0)); e_lr <= e_pc + 1;
                        elsif v_op = OP_SPC and v_arg(1 downto 0) = "00" then e_pc <= e_lr;
                        else e_pc <= e_pc + 1; end if;
                        x_mul <= '0'; x_shr <= '0'; x_halt <= '0'; x_out <= '0'; x_st <= '0';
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
                            when OP_SPC  => x_halt <= v_arg(0);
                            when others  => null;
                        end case;
                        e_ph <= "10";
                    when others =>
                        v_shift := x_shift; v_last := '1';
                        if x_gate = '0' then v_bx := (others => '0');
                        elsif x_subr = '1' then v_bx := not e_b;
                        else v_bx := e_b; end if;
                        v_t := (e_acc & '1') + (v_bx & (x_subr and x_gate));
                        v_sum := v_t(37 downto 1);
                        if x_mul = '1' or x_shr = '1' then
                            if x_cz = '0' then v_last := '0'; end if;
                            e_cnt <= e_cnt - 1;
                            if e_cnt = 1 then x_cz <= '1'; x_subr <= x_mul; end if;
                            if x_mul = '1' then x_gate <= v_sum(1); end if;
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
                e_ir <= C_SB_UC(to_integer(e_pc));
            end if;

            -- auto-range counts of the field just drawn
            if s_zgo = '1' then
                k_lo <= a_lo; k_hi <= a_hi; k_n <= a_n;
            end if;

            -- OUT: the field's constants
            if e_out = '1' then
                case to_integer(unsigned(e_irf(4 downto 0))) is
                    when 0  => e_adr <= unsigned(e_acc(8 downto 0));
                    when 1  => c_lo  <= unsigned(e_acc(15 downto 0));
                    when 2  => c_hi  <= unsigned(e_acc(15 downto 0));
                    when 3  => c_spf <= unsigned(e_acc(15 downto 0)); c_es <= unsigned(e_acc(17 downto 16));
                    when 4  => c_gc  <= unsigned(e_acc(11 downto 0));
                    when 5  => c_gh  <= unsigned(e_acc(11 downto 0));
                    when 6  => c_slw <= unsigned(e_acc(13 downto 0));
                    when 7  => c_kr  <= e_acc(15 downto 0);
                    when 8  => c_c13 <= unsigned(e_acc(15 downto 0));
                    when 9  => c_shd <= unsigned(e_acc(13 downto 0));
                    when 10 => c_f64 <= unsigned(e_acc(4 downto 0));
                    when 11 => c_wx  <= e_acc(11 downto 0);
                    when 12 => c_wy  <= e_acc(11 downto 0);
                    when 13 => c_w0  <= e_acc(19 downto 0);
                    when 14 => c_hr1 <= unsigned(e_acc(13 downto 0));
                    when 15 => c_hr2 <= unsigned(e_acc(16 downto 0));
                    when 16 => c_o1s <= unsigned(e_acc(15 downto 0));
                    when 17 => c_dos <= unsigned(e_acc(15 downto 0));
                    when 18 => c_oss <= unsigned(e_acc(15 downto 0));
                    when 24 => c_x1 <= e_acc(12 downto 0);
                    when 25 => c_y1 <= e_acc(12 downto 0);
                    when 26 => c_x2 <= e_acc(12 downto 0);
                    when 27 => c_y2 <= e_acc(12 downto 0);
                    when others => null;
                end case;
            end if;
        end if;
    end process p_eng;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked start 3/4 clocks after the source's avid rise, field-latched width)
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
    -- [S] SOURCE PATH (source timing).  cq = the pixel's phase in its 8-px cell (0 at column 0); window c = the
    -- 8 clocks in which stage 1 holds cell c.  Cell c, by clock n after its window:
    --   slew unit (issue -> result 4 clocks later):  0 V1 += b (sum8 x 32 - V1)   4 V2 += b (V1' - V2)
    --                                               18 H1 += a (t - H1)          22 H2 += a (H1' - H2)
    --   8 store write, auto-range flags, V2' - lo   10 clamp   11 x'' = x >> es
    --   multiplier (13 x 12, a nibble a clock): 9 .. 11 hills x GH, 12 .. 14 x'' (Osc: osc x 8) x GC
    --   17 t = clamp((P1 + P2) >> 8 + torn noise)   27 interpolator load (T ramps H2(c - 1) -> H2(c))
    -- The hills unit works on cell c during window c: the sea + seven ridge reads (ROM), the disc distances (one
    -- squarer), the sun, the Osc picture; the torn noise during window c + 1.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l   : unsigned(7 downto 0);
        variable v_tg  : unsigned(15 downto 0);
        variable v_sx  : unsigned(15 downto 0);
        variable v_m   : unsigned(3 downto 0);
        variable v_s   : unsigned(2 downto 0);
        variable v_rn  : signed(20 downto 0);
        variable v_du  : unsigned(16 downto 0);
        variable v_ru  : unsigned(20 downto 0);
        variable v_r   : signed(20 downto 0);
        variable v_o   : signed(18 downto 0);
        variable v_x   : signed(17 downto 0);
        variable v_t   : signed(18 downto 0);
        variable v_p   : unsigned(25 downto 0);
        variable v_b   : signed(7 downto 0);
        variable v_a   : signed(13 downto 0);
        variable v_h   : unsigned(9 downto 0);
        variable v_e   : signed(12 downto 0);
        variable v_n   : signed(12 downto 0);
        variable v_u8  : unsigned(7 downto 0);
        variable v_nu  : unsigned(11 downto 0);
        variable v_da, v_db : signed(13 downto 0);
        variable v_hp  : signed(14 downto 0);
        variable v_np  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- stage 1: (Y >> 2) - 64, the cell index, the cell phase
            v_l := unsigned(data_in.y(9 downto 2));
            if v_l > 64 then s_lin <= v_l - 64; else s_lin <= (others => '0'); end if;
            s_lav   <= data_in.avid;
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then s_wcol <= s_wcol + 1; else s_wcol <= (others => '0'); end if;
            if s_zone = '1' then
                s_yvn <= resize(shift_right(s_ys, 1), 20); s_fln <= '1';
            end if;
            if data_in.avid = '1' and s_lav = '0' then      -- (after the zone: the first line's step wins)
                cq <= (others => '0');
                s_yv <= s_yvn; s_yvn <= s_yvn + resize(s_ys, 20);
                s_fl <= s_fln; s_fln <= '0';
            else
                cq <= cq + 1;
            end if;

            -- stage 2: eight-pixel cell sums, cell flags
            if cq = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
            if cq = 7 then
                s_sum8 <= s_acc + s_lin;
                vw(1) <= s_lav; vw(2) <= vw(1); vw(3) <= vw(2); vw(4) <= vw(3);
                if s_lav = '1' and s_lcell = 0 then fw(1) <= '1'; else fw(1) <= '0'; end if;
                fw(2) <= fw(1); fw(3) <= fw(2); fw(4) <= fw(3);
                ci1 <= s_lcell; ci2 <= ci1;
            end if;
            -- cell store: read the cell's state during its window (fabric copy valid at clock 0 .. 7)
            if cq = 5 then st_ra <= s_lcell; end if;
            st_f <= st_q;

            -- slew unit: out = x + round((target - x) m >> (s + 3)); the first line / first cell take the target
            v_m := c_slw(3 downto 0); v_s := c_slw(6 downto 4);
            case to_integer(cq) is
                when 0 =>
                    v_tg := s_sum8 & "00000"; v_sx := unsigned(st_f(31 downto 16));
                    if s_fl = '1' then v_m := "1000"; v_s := "000"; end if;
                when 4 =>
                    v_tg := su_o; v_sx := unsigned(st_f(15 downto 0));
                    if s_fl = '1' then v_m := "1000"; v_s := "000"; end if;
                when 2 =>
                    v_tg := s_t; v_sx := s_h1;
                    v_m := c_slw(10 downto 7); v_s := c_slw(13 downto 11);
                    if fw(3) = '1' then v_m := "1000"; v_s := "000"; end if;
                when others =>
                    v_tg := su_o; v_sx := s_h2;
                    v_m := c_slw(10 downto 7); v_s := c_slw(13 downto 11);
                    if fw(3) = '1' then v_m := "1000"; v_s := "000"; end if;
            end case;
            su_d <= signed(resize(v_tg, 17)) - signed(resize(v_sx, 17));
            su_x1 <= v_sx; su_m <= v_m; su_s <= v_s;
            v_du := unsigned(not su_d(16) & std_logic_vector(su_d(15 downto 0)));
            v_ru := shift_left(resize(v_du, 21), 3);
            if su_m(2) = '1' then v_ru := v_ru + shift_left(resize(v_du, 21), 2); end if;
            if su_m(1) = '1' then v_ru := v_ru + shift_left(resize(v_du, 21), 1); end if;
            if su_m(0) = '1' then v_ru := v_ru + resize(v_du, 21); end if;
            su_dm <= signed(v_ru);
            -- rounding bit of the next stage's shift | -(8 + m) 2^16 (bits 16 .. 20 = 24 - m, no adder)
            v_rn := (others => '0');
            if su_s > 4 then v_rn(6) := '1'; else v_rn(to_integer(su_s) + 2) := '1'; end if;
            v_rn(20 downto 16) := signed(to_unsigned(24, 5) - resize(su_m(2 downto 0), 5));
            su_c <= v_rn;
            su_x2 <= su_x1; su_s2 <= su_s;
            v_r := su_dm + su_c;
            case to_integer(su_s2) is
                when 0      => su_r <= resize(shift_right(v_r, 3), 18);
                when 1      => su_r <= resize(shift_right(v_r, 4), 18);
                when 2      => su_r <= resize(shift_right(v_r, 5), 18);
                when 3      => su_r <= resize(shift_right(v_r, 6), 18);
                when others => su_r <= resize(shift_right(v_r, 7), 18);
            end case;
            su_x3 <= su_x2;
            v_o := signed(resize(su_x3, 19)) + resize(su_r, 19);
            if v_o < 0 then su_o <= (others => '0');
            elsif v_o > 65535 then su_o <= (others => '1');
            else su_o <= unsigned(v_o(15 downto 0)); end if;
            -- slew results: V1' at clock 4, V2' at 8 (= 0), H1' at 22 (= 6), H2' at 26 (= 2)
            if cq = 4 then s_v1n <= su_o; end if;
            if cq = 6 then s_h1 <= su_o; end if;
            if cq = 2 then s_h2 <= su_o; end if;

            -- clock 8: store write, auto-range flags, V2' - lo; 9 clamp; 10 >> es
            if cq = 0 then
                st_we <= vw(2); st_wa <= ci2; st_wd <= std_logic_vector(s_v1n) & std_logic_vector(su_o);
                if su_o <= c_lo then a_flo <= '1'; else a_flo <= '0'; end if;
                if su_o >= c_hi then a_fhi <= '1'; else a_fhi <= '0'; end if;
                a_cnt <= vw(2);
                s_xl <= signed(resize(su_o, 18)) - signed(resize(c_lo, 18));
            else
                st_we <= '0'; a_cnt <= '0';
            end if;
            if s_zgo = '1' then
                a_lo <= (others => '0'); a_hi <= (others => '0'); a_n <= (others => '0');
            elsif a_cnt = '1' then
                if a_flo = '1' then a_lo <= a_lo + 1; end if;
                if a_fhi = '1' then a_hi <= a_hi + 1; end if;
                a_n <= a_n + 1;
            end if;
            if cq = 1 then
                if s_xl < 0 then s_xc <= (others => '0');
                elsif s_xl > signed(resize(c_spf, 18)) then s_xc <= c_spf;
                else s_xc <= unsigned(s_xl(15 downto 0)); end if;
            end if;
            if cq = 2 then
                case to_integer(c_es) is
                    when 0      => s_xpp <= s_xc(12 downto 0);
                    when 1      => s_xpp <= s_xc(13 downto 1);
                    when 2      => s_xpp <= s_xc(14 downto 2);
                    when others => s_xpp <= s_xc(15 downto 3);
                end case;
            end if;

            -- multiplier: issue a nibble a clock (hills at 1 .. 3, camera / Osc at 4 .. 6), product of the
            -- registered nibble, accumulate
            case to_integer(cq) is
                when 1 => m_a <= s_hl & "000"; m_n <= c_gh(3 downto 0); m_j <= "00";
                when 2 => m_n <= c_gh(7 downto 4); m_j <= "01";
                when 3 => m_n <= c_gh(11 downto 8); m_j <= "10";
                when 4 =>
                    if s_src = '1' then m_a <= s_osch & "000"; else m_a <= s_xpp; end if;
                    m_n <= c_gc(3 downto 0); m_j <= "00";
                when 5 => m_n <= c_gc(7 downto 4); m_j <= "01";
                when 6 => m_n <= c_gc(11 downto 8); m_j <= "10";
                when others => m_j <= "11";
            end case;
            m_pp <= m_a * m_n;
            p_j <= m_j;
            case p_j is
                when "00"   => m_acc <= resize(m_pp, 25);
                when "01"   => m_acc <= m_acc + shift_left(resize(m_pp, 25), 4);
                when "10"   => m_acc <= m_acc + shift_left(resize(m_pp, 25), 8);
                when others => null;
            end case;
            if cq = 6 then s_p2 <= m_acc; end if;
            -- clock 17: t = clamp((P1 + P2) >> 8 + Tn, 0, N - 1/8192)
            if cq = 1 then
                v_p := resize(m_acc, 26) + resize(s_p2, 26);
                v_t := signed(resize(v_p(25 downto 8), 19)) + resize(s_tn2, 19);
                if v_t < 0 then s_t <= (others => '0');
                elsif v_t > signed(resize(c_nmax, 19)) then s_t <= c_nmax;
                else s_t <= unsigned(v_t(15 downto 0)); end if;
            end if;

            -- tone line write: H2' of cell c at clock 27 (cq 3 of window c + 4); address = cell (reset at cell 0)
            if cq = 3 then
                tl_we <= vw(4); fl_we <= vw(4) and s_fl; tl_wd <= std_logic_vector(s_h2);
                if fw(4) = '1' then tl_wa <= (others => '0'); else tl_wa <= tl_wa + 1; end if;
            else
                tl_we <= '0'; fl_we <= '0';
            end if;

            ------------------------------------------------------------------
            -- hills unit: cell grid accumulators (virtual x of the cell from cell 0, profile phases Q8.8)
            if s_lav = '0' then
                h_xc <= (others => '0'); h_w0 <= c_o1s; h_w1 <= c_dos; h_w2 <= c_oss;
            elsif cq = 7 then
                h_xc <= h_xc + resize(c_hr1(4 downto 0), 12);
                h_w0 <= h_w0 + resize(c_hr1(13 downto 5), 16);
                h_w1 <= h_w1 + resize(c_hr2(6 downto 0), 16);
                h_w2 <= h_w2 + resize(c_hr2(16 downto 7), 16);
            end if;
            if cq = 0 then h_rs <= h_w0; else h_rs <= h_rs + h_w1; end if;
            -- ROM address: the sea at slot 0, ridge k at slot k (the phases already hold the drift)
            if cq = 0 then h_a <= h_w2(15 downto 8); else h_a <= h_rs(15 downto 8); end if;
            h_t1 <= cq; h_t2 <= h_t1; h_t3 <= h_t2;
            -- base - y (ridge k at 243 + 113.3 (k - 1) virtual lines), y - 300 for the sea
            case to_integer(h_t2) is
                when 0      => h_by <= signed(resize(s_yv(19 downto 8), 13)) - to_signed(300, 13);
                when 1      => h_by <= to_signed(243, 13) - signed(resize(s_yv(19 downto 8), 13));
                when 3 | 5  => h_by <= h_by + 114;
                when others => h_by <= h_by + 113;
            end case;
            if h_t3 = 0 then v_b := signed(r_ex_f(7 downto 0)); else v_b := signed(r_ex_f(15 downto 8)); end if;
            h_d <= resize(v_b, 13) + h_by;
            h_t4 <= h_t3;
            -- ridge coverage in 16ths (a 16-line soft edge: the cut contour then runs smoothly between cells),
            -- the sea's tone
            if h_d < -8 then h_c5 <= (others => '0');
            elsif h_d > 8 then h_c5 <= to_unsigned(16, 5);
            else v_e := h_d + 8; h_c5 <= unsigned(v_e(4 downto 0)); end if;
            h_t5 <= h_t4; h_t6 <= h_t5;
            -- the sea's tone 635 - 0.86 (y - sea line), one add a stage (used at cq 1 of the next window)
            if h_t4 = 0 then
                h_sa <= resize(h_d, 14) - resize(shift_right(h_d, 3), 14);
                h_s6 <= resize(shift_right(h_d, 6), 7);
            end if;
            if h_t5 = 0 then h_sb <= h_sa - resize(h_s6, 14); end if;
            if h_t6 = 0 then
                v_a := to_signed(635, 14) - h_sb;
                if h_sb > 635 then h_sea <= (others => '0');
                elsif h_sb < 0 then h_sea <= to_unsigned(635, 10);
                else h_sea <= unsigned(v_a(9 downto 0)); end if;
            end if;
            if h_t5 = 1 then h_cnt <= resize(h_c5, 7);
            elsif h_t5 /= 0 then h_cnt <= h_cnt + h_c5; end if;
            -- the hills' tone (16ths x 9.125) and the sun (only in the sky): tone - sun (tone - 717) / 8
            if cq = 5 then
                h_tt <= resize(shift_left(resize(h_cnt, 10), 3) + resize(h_cnt, 10)
                               + resize(shift_right(h_cnt, 3), 10), 10);
            end if;
            if cq = 6 then
                h_hd <= signed(resize(h_tt, 11)) - to_signed(717, 11);
                if h_tt > 819 then h_s8m <= h_s8; else h_s8m <= (others => '0'); end if;
            end if;
            if cq = 7 then
                v_hp := (others => '0');
                for k in 0 to 3 loop
                    if h_s8m(k) = '1' then v_hp := v_hp + shift_left(resize(h_hd, 15), k); end if;
                end loop;
                h_hp <= v_hp;
            end if;
            if cq = 0 then
                v_e := signed(resize(h_tt, 13)) - resize(shift_right(h_hp, 3), 13);
                s_hl <= unsigned(v_e(9 downto 0));
            end if;

            -- disc distances (2-px units, clamped to 255) on one squarer: dx1, dx2 (cell), dy1, dy2 (line)
            if cq(1) = '0' then v_da := signed(resize(h_xc, 14)); else v_da := signed(resize(s_yv(19 downto 8), 14)); end if;
            case to_integer(cq(1 downto 0)) is
                when 0      => v_db := resize(c_x1, 14);
                when 1      => v_db := resize(c_x2, 14);
                when 2      => v_db := resize(c_y1, 14);
                when others => v_db := resize(c_y2, 14);
            end case;
            h_dr <= v_da - v_db;
            v_a := abs(h_dr);
            if v_a > 511 then sq_a <= (others => '1'); else sq_a <= unsigned(v_a(8 downto 1)); end if;
            sq <= unsigned(sq_q);
            case to_integer(cq) is
                when 4      => h_q1 <= sq;
                when 5      => h_q2 <= sq;
                when 6      => h_s1 <= resize(h_q1, 17) + sq;
                when 7      => h_s2 <= resize(h_q2, 17) + sq;
                when others => null;
            end case;
            if cq = 7 then        -- disc 1 (radius 256): the Osc's moon, a dome 1 .. 0 (cut into rings)
                if h_s1 < 16368 then h_dm1 <= to_unsigned(1023, 10) - h_s1(13 downto 4);
                else h_dm1 <= (others => '0'); end if;
            end if;
            if cq = 0 then        -- disc 2: the sun (radius 128, coverage in eighths over 8 px) / the Osc's sun
                v_a := shift_right(to_signed(4096, 14) - signed(resize(h_s2, 14)), 6) + 4;
                if h_s2 >= 4096 + 256 then h_s8 <= (others => '0');
                elsif v_a > 8 then h_s8 <= to_unsigned(8, 4);
                else h_s8 <= unsigned(v_a(3 downto 0)); end if;
                if h_s2 < 8184 then h_dm2 <= to_unsigned(1023, 10) - h_s2(12 downto 3);
                else h_dm2 <= (others => '0'); end if;
                s_osch <= h_osc;
            end if;
            if cq = 1 then        -- Osc picture: sun and moon over the sea
                if h_dm1 > h_sea then h_om <= h_dm1; else h_om <= h_sea; end if;
            end if;
            if cq = 2 then
                if h_dm2 > h_om then h_osc <= h_dm2; else h_osc <= h_om; end if;
            end if;

            -- torn-edge noise of cell c (window c + 1): hash(cell, band), hash(cell, band + 1), 16-line bands,
            -- lerp by the line; x N x 2 (+-0.19 of a level: a ragged deckle, no confetti in flat sheets)
            case to_integer(cq) is
                when 0      => n_in <= ci1 & s_yv(19 downto 12);
                when 1      => n_in <= ci1 & (s_yv(19 downto 12) + 1);
                when others => null;
            end case;
            n_h1 <= (n_in + x"9E37") xor rotate_left(n_in, 6);
            n_h2 <= n_h1 + rotate_left(n_h1, 9);
            n_h3 <= n_h2 xor shift_right(n_h2, 7);
            if cq = 4 then n_n0 <= signed(n_h3(11 downto 4)); end if;
            if cq = 5 then n_dn <= resize(signed(n_h3(11 downto 4)), 9) - resize(n_n0, 9); end if;
            if cq = 6 then
                v_np := (others => '0');
                for k in 0 to 3 loop
                    if s_yv(8 + k) = '1' then v_np := v_np + shift_left(resize(n_dn, 13), k); end if;
                end loop;
                n_p <= v_np;
            end if;
            if cq = 7 then
                n_8 <= resize(resize(n_n0, 13) + shift_right(n_p, 4), 8);
            end if;
            if cq = 0 then        -- (window c + 2's first clock: cell c's noise x (N + 1), offset binary)
                v_u8 := unsigned(not n_8(7) & std_logic_vector(n_8(6 downto 0)));
                v_nu := (others => '0');
                if s_m1(0) = '1' then v_nu := v_nu + resize(v_u8, 12); end if;
                if s_m1(1) = '1' then v_nu := v_nu + shift_left(resize(v_u8, 12), 1); end if;
                if s_m1(2) = '1' then v_nu := v_nu + shift_left(resize(v_u8, 12), 2); end if;
                if s_m1(3) = '1' then v_nu := v_nu + shift_left(resize(v_u8, 12), 3); end if;
                n_nu <= v_nu;
            end if;
            if cq = 1 then
                v_n := signed(resize(n_nu, 13)) - signed(resize(shift_left(resize(s_m1, 12), 7), 13));
                if s_torn = '1' then s_tn1 <= shift_left(resize(v_n, 14), 1); else s_tn1 <= (others => '0'); end if;
            end if;
            if cq = 0 then s_tn2 <= s_tn1; end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH (generated timing; register K holds the pixel whose avid is av(K))
    --   1 tone (Order flip)   2 sheet L + 1/8 soft edge; M buffer read address x + k + 1   3 EBR   4 fabric
    --   5 taps (line above)   6 blur term   7 x blur   8 g   9 S = g - c   10 M = max(h, S), rise / drop, S - h,
    --   keyline   11 lit code, M write, shade x m   12 shade, lit, palette address   13 EBR, F   14 fabric
    --   15 lit edge   16 x F   17 sums, cool tint   18 clamp   19 compose (gated)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_l, v_aa, v_lp, v_lc : unsigned(2 downto 0);
        variable v_ra  : signed(12 downto 0);
        variable v_dl  : unsigned(3 downto 0);
        variable v_h   : signed(13 downto 0);
        variable v_sd  : signed(13 downto 0);
        variable v_a1, v_a2 : signed(16 downto 0);
        variable v_c   : unsigned(1 downto 0);
        variable v_th  : unsigned(2 downto 0);
        variable v_sh  : unsigned(12 downto 0);
        variable v_f   : signed(8 downto 0);
        variable v_flu : unsigned(4 downto 0);
        variable v_gb  : unsigned(6 downto 0);
        variable v_g3  : std_logic_vector(2 downto 0);
        variable v_yy  : signed(11 downto 0);
        variable v_cc  : signed(11 downto 0);
        variable v_y   : unsigned(16 downto 0);
        variable v_u5, v_v5 : signed(15 downto 0);
        variable v_t8  : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            if g_start = '1' then p_x <= (others => '0'); elsif g_avid = '1' then p_x <= p_x + 1; end if;
            if av(9) = '1' and av(10) = '1' then w_x <= w_x + 1; else w_x <= (others => '0'); end if;

            -- per line: shadow offset k and loss c with a 4-bit ordered dither by line, fall-off plane start
            if s_zone = '1' then
                o_line <= (others => '0'); ol_first <= '1'; ol_wl <= c_w0;
                ol_kd <= c_kr; ol_c9 <= resize(shift_right(c_c13, 5), 12);
                o_lfsr <= x"ACE1";
            elsif av(0) = '0' and av(1) = '1' then
                o_line <= o_line + 1; ol_first <= '0'; ol_wl <= ol_wl + resize(c_wy, 20);
                v_dl := o_line(3 downto 0) + 1;
                v_dl := v_dl(0) & v_dl(1) & v_dl(2) & v_dl(3);
                ol_kd <= c_kr + signed(resize(v_dl & "00000000", 16));
                ol_c9 <= resize(shift_right(resize(c_c13, 17) + resize(v_dl & '0', 17), 5), 12);
            end if;
            if g_start = '1' then
                l_kint <= ol_kd(15 downto 12); l_c9 <= ol_c9; l_first <= ol_first; o_fw <= ol_wl;
            else
                o_fw <= o_fw + resize(c_wx, 20);
            end if;
            if av(12) = '1' then
                o_lfsr <= o_lfsr(14 downto 0) & (o_lfsr(15) xor o_lfsr(13) xor o_lfsr(12) xor o_lfsr(10));
            end if;

            -- 0 the tone of the pixel: the line above's cells, centred: pixel x = 8c - 4 + i shows
            --   H(c - 1) + i (H(c) - H(c - 1)) / 8 (H clamped to the line's cells); the next cell is read ahead
            if g_start = '1' then
                t_q16 <= unsigned(tl_f); t_t8 <= signed(resize(unsigned(tl_f) & "000", 20)); t_d <= (others => '0');
                s_tv <= unsigned(tl_f); tl_ra <= to_unsigned(1, 8);
            elsif g_avid = '1' then
                if p_x(2 downto 0) = "011" then
                    t_t8 <= signed(resize(t_q16 & "000", 20));
                    t_d <= signed(resize(unsigned(tl_f), 17)) - signed(resize(t_q16, 17));
                    t_q16 <= unsigned(tl_f); s_tv <= t_q16;
                    if tl_ra /= g_wm1(10 downto 3) then tl_ra <= tl_ra + 1; end if;
                else
                    v_t8 := t_t8 + resize(t_d, 20);
                    t_t8 <= v_t8; s_tv <= unsigned(v_t8(18 downto 3));
                end if;
            else
                tl_ra <= (others => '0');
            end if;
            -- 1
            if s_order = '1' then p1_t <= c_nmax - s_tv; else p1_t <= s_tv; end if;
            p1_x <= p_x;
            -- 2 sheet level and the soft edge (the last 1/8 of a level, in eighths); read x + k + 1
            v_l := p1_t(15 downto 13);
            if p1_t(12 downto 8) = "11111" and v_l /= s_n1 then v_aa := p1_t(7 downto 5); else v_aa := "000"; end if;
            pq(2) <= v_l & v_aa;
            for k in 3 to 12 loop pq(k) <= pq(k - 1); end loop;
            v_ra := signed(resize(p1_x, 13)) + resize(l_kint, 13) + 1;
            if v_ra < 0 or v_ra > signed(resize(g_wm1, 13)) then
                oor(2) <= '1'; mb_ra <= (others => '0');
            else
                oor(2) <= '0'; mb_ra <= unsigned(v_ra(10 downto 0));
            end if;
            oor(3) <= oor(2); oor(4) <= oor(3);
            -- 4
            mb_f <= mb_q;
            -- 5 taps of the line above (first line, or off the edge: none)
            if l_first = '1' or oor(4) = '1' then
                e0 <= (others => '0'); e0c <= "11"; e0l <= (others => '0'); e0v <= '0';
            else
                e0 <= unsigned(mb_f(15 downto 5)); e0c <= mb_f(4 downto 3); e0l <= unsigned(mb_f(2 downto 0));
                e0v <= '1';
            end if;
            e1 <= e0; e1c <= e0c; e1l <= e0l; e1v <= e0v; e2 <= e1;
            -- 6 blur term; the lit code and sheet of the line above at x + k
            p6_lap <= signed(resize(e2, 13)) + signed(resize(e0, 13)) - shift_left(signed(resize(e1, 13)), 1);
            p6_e1 <= e1;
            pcp(6) <= e1c; pla(6) <= e1l; pva(6) <= e1v;
            for k in 7 to 10 loop pcp(k) <= pcp(k - 1); end loop;
            for k in 7 to 9 loop pla(k) <= pla(k - 1); pva(k) <= pva(k - 1); end loop;
            -- 7 blur x lap partials (blur = K3 / 64)
            v_a1 := (others => '0'); v_a2 := (others => '0');
            if c_shd(7) = '1' then v_a1 := resize(p6_lap, 17); end if;
            if c_shd(8) = '1' then v_a2 := shift_left(resize(p6_lap, 17), 1); end if;
            p7_ap1 <= v_a1 + v_a2;
            v_a1 := (others => '0'); v_a2 := (others => '0');
            if c_shd(9) = '1' then v_a1 := shift_left(resize(p6_lap, 17), 2); end if;
            if c_shd(10) = '1' then v_a2 := shift_left(resize(p6_lap, 17), 3); end if;
            p7_ap2 <= v_a1 + v_a2;
            p7_e1 <= p6_e1;
            -- 8 g = M + blur lap / 64
            v_a1 := p7_ap1 + p7_ap2;
            p8_g <= signed(resize(p7_e1, 13)) + resize(shift_right(v_a1, 6), 13);
            -- 9 S
            p9_s <= resize(p8_g, 14) - signed(resize(l_c9, 14));
            p9_g <= p8_g;
            -- 10 M = max(h, S); rise / drop (h against g = S + c); S - h; keyline
            v_l := pq(9)(5 downto 3);
            v_h := signed(shift_left(resize(pq(9), 14), 5));
            if p9_s > v_h then
                if p9_s > 2047 then p10_m <= (others => '1'); else p10_m <= unsigned(p9_s(10 downto 0)); end if;
            else
                p10_m <= unsigned(v_h(10 downto 0));
            end if;
            v_sd := v_h - resize(p9_g, 14);
            if v_sd > 128 then p10_rise <= '1'; else p10_rise <= '0'; end if;
            if v_sd < -64 then p10_drop <= '1'; else p10_drop <= '0'; end if;
            v_sd := p9_s - v_h;
            if v_sd < 0 then p10_sd <= (others => '0');
            elsif v_sd > 511 then p10_sd <= (others => '1');
            else p10_sd <= unsigned(v_sd(8 downto 0)); end if;
            if (v_l /= pq(11)(5 downto 3) and av(11) = '1') or (pva(9) = '1' and v_l /= pla(9)) then
                p10_ink <= '1';
            else
                p10_ink <= '0';
            end if;
            -- 11 lit code (0 .. 2 rows since a rise, 3 = none), the M buffer write, shade x m, dithered level
            if l_first = '1' or p10_drop = '1' then v_c := "11";
            elsif p10_rise = '1' then v_c := "00";
            elsif pcp(10) = "11" then v_c := "11";
            else v_c := unsigned(pcp(10)) + 1; end if;
            p11_code <= v_c;
            mb_we <= av(10); mb_wa <= w_x;
            mb_wd <= std_logic_vector(p10_m) & std_logic_vector(v_c) & std_logic_vector(pq(10)(5 downto 3));
            p11_sm <= p10_sd * c_shd(3 downto 0);
            p11_ink <= p10_ink and s_key;
            case to_integer(w_x(1 downto 0) & o_line(1 downto 0)) is      -- 4 x 4 ordered dither, 0 .. 7
                when 0 => v_th := "000"; when 1 => v_th := "110"; when 2 => v_th := "001"; when 3 => v_th := "111";
                when 4 => v_th := "100"; when 5 => v_th := "010"; when 6 => v_th := "101"; when 7 => v_th := "011";
                when 8 => v_th := "001"; when 9 => v_th := "111"; when 10 => v_th := "000"; when 11 => v_th := "110";
                when 12 => v_th := "101"; when 13 => v_th := "011"; when 14 => v_th := "100"; when others => v_th := "010";
            end case;
            v_lp := pq(10)(5 downto 3);
            if pq(10)(2 downto 0) > v_th then v_lp := v_lp + 1; end if;
            p11_lp <= v_lp;
            -- 12 shade (6 bits), lit edge, palette address
            v_sh := shift_right(p11_sm, to_integer(c_shd(6 downto 4)));
            if v_sh > 40 then p12_shade <= to_unsigned(40, 6); else p12_shade <= v_sh(5 downto 0); end if;
            if p11_code < c_shd(12 downto 11) and pq(11)(5 downto 3) /= 0 and c_shd(13) = '1' and s_back = '0' then
                p12_lit <= '1';
            else
                p12_lit <= '0';
            end if;
            p12_ink <= p11_ink;
            if s_back = '1' then
                pal_ra <= '1' & s_set & C_SB_BIDX(to_integer(s_n1 & p11_lp));
            else
                if s_order = '1' then v_lc := s_n1 - p11_lp; else v_lc := p11_lp; end if;
                pal_ra <= "00" & s_set & C_SB_IDX(to_integer(s_n1 & v_lc));
            end if;
            -- 13 brightness factor F (1/64): 64 - shade - fall-off + grain; keyline ink 12.  Every operand is
            --    unsigned and zero-extended (a sign-extended operand put one net on two LUT inputs: router1 hangs)
            if o_fw(19) = '1' then v_flu := (others => '0');
            elsif o_fw(18 downto 17) /= "00" or unsigned(o_fw(16 downto 12)) > c_f64 then v_flu := c_f64;
            else v_flu := unsigned(o_fw(16 downto 12)); end if;
            v_g3 := o_lfsr(2 downto 0) xor std_logic_vector(pq(12)(5 downto 3));
            case v_g3 is                  -- 64 + g - (g >> 2), g = signed 3 bits
                when "000" => v_gb := to_unsigned(64, 7); when "001" => v_gb := to_unsigned(65, 7);
                when "010" => v_gb := to_unsigned(66, 7); when "011" => v_gb := to_unsigned(67, 7);
                when "100" => v_gb := to_unsigned(61, 7); when "101" => v_gb := to_unsigned(62, 7);
                when "110" => v_gb := to_unsigned(63, 7); when others => v_gb := to_unsigned(64, 7);
            end case;
            if p12_ink = '1' then
                v_f := to_signed(12, 9);
            elsif s_back = '1' then
                v_f := signed(resize(v_gb, 9)) - signed(resize(v_flu, 9));
            else
                v_f := signed(resize(v_gb, 9)) - signed(resize(p12_shade, 9)) - signed(resize(v_flu, 9));
            end if;
            if v_f < 0 then p13_f <= (others => '0'); else p13_f <= unsigned(v_f(6 downto 0)); end if;
            p13_lit <= p12_lit;
            -- 14 (palette fabric copy in p_pal)
            p14_f <= p13_f; p14_lit <= p13_lit;
            -- 15 the lit cut edge (0.69 x colour + 0.34)
            v_yy := signed(resize(unsigned(pal_f(29 downto 20)), 12)) - 64;
            if v_yy < 0 then v_yy := (others => '0'); end if;
            if p14_lit = '1' then v_yy := v_yy - shift_right(v_yy, 2) - shift_right(v_yy, 4) + 298; end if;
            p15_y <= unsigned(v_yy(9 downto 0));
            v_cc := signed(resize(unsigned(pal_f(19 downto 10)), 12)) - 512;
            if p14_lit = '1' then v_cc := v_cc - shift_right(v_cc, 2) - shift_right(v_cc, 4); end if;
            p15_u <= v_cc(10 downto 0);
            v_cc := signed(resize(unsigned(pal_f(9 downto 0)), 12)) - 512;
            if p14_lit = '1' then v_cc := v_cc - shift_right(v_cc, 2) - shift_right(v_cc, 4); end if;
            p15_v <= v_cc(10 downto 0);
            p15_f <= p14_f;
            -- 16 x F partials (luma 7 bits, chroma 5 bits)
            p16_y1 <= p15_y * p15_f(6 downto 3);
            p16_y2 <= p15_y * p15_f(2 downto 0);
            v_u5 := (others => '0'); v_v5 := (others => '0');
            for k in 0 to 4 loop
                if p15_f(k + 2) = '1' then
                    v_u5 := v_u5 + shift_left(resize(p15_u, 16), k);
                    v_v5 := v_v5 + shift_left(resize(p15_v, 16), k);
                end if;
            end loop;
            p16_u <= v_u5; p16_v <= v_v5;
            p16_f <= p15_f;
            -- 17 sums; the shadow's cool tint
            v_y := shift_left(resize(p16_y1, 17), 3) + resize(p16_y2, 17);
            if v_y(16 downto 6) > 895 then p17_y <= to_unsigned(895, 10); else p17_y <= v_y(15 downto 6); end if;
            p17_u <= resize(shift_right(p16_u, 4), 12);
            p17_v <= resize(shift_right(p16_v, 4), 12);
            if p16_f < 64 then
                p17_tu <= resize(shift_right(to_unsigned(64, 7) - p16_f, 2), 6);
                p17_tv <= resize(shift_right(to_unsigned(64, 7) - p16_f, 1), 6);
            else
                p17_tu <= (others => '0'); p17_tv <= (others => '0');
            end if;
            -- 18 chroma about 512, clamped
            p18_y <= p17_y;
            v_yy := to_signed(512, 12) + p17_u - signed(resize(p17_tu, 12));
            if v_yy < 0 then p18_u <= (others => '0'); elsif v_yy > 1023 then p18_u <= (others => '1');
            else p18_u <= unsigned(v_yy(9 downto 0)); end if;
            v_yy := to_signed(512, 12) + p17_v + signed(resize(p17_tv, 12));
            if v_yy < 0 then p18_v <= (others => '0'); elsif v_yy > 1023 then p18_v <= (others => '1');
            else p18_v <= unsigned(v_yy(9 downto 0)); end if;
            -- 19 compose (black outside the generated avid)
            if av(18) = '0' then
                c_y <= to_unsigned(64, 10); c_u <= to_unsigned(512, 10); c_v <= to_unsigned(512, 10);
            else
                c_y <= p18_y + 64; c_u <= p18_u; c_v <= p18_v;
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [F] Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent 8-sums, resynced to neutral once
    -- 8 blank samples are in), luma [1 2 1]/4 at the same centre, luma 13/16, the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_bah <= s_bah(6 downto 0) & av(18);
            yd(1) <= c_y;
            for k in 2 to 5 loop yd(k) <= yd(k - 1); end loop;
            if s_bah = "00000000" then
                s_bau <= to_unsigned(1024, 11); s_bav <= to_unsigned(1024, 11);
            else
                s_bau <= s_bau + c_u(9 downto 2) - unsigned(s_fa(15 downto 8));
                s_bav <= s_bav + c_v(9 downto 2) - unsigned(s_fa(7 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_s := resize(yd(5), 12) + shift_left(resize(yd(4), 12), 1) + resize(yd(3), 12);
            o_y1 <= v_s(11 downto 2);
            v_s := resize(s_bau, 12) + s_baud; o_u2 <= v_s(11 downto 2);
            v_s := resize(s_bav, 12) + s_bavd; o_v2 <= v_s(11 downto 2);
            if o_y1 > 64 then v_dl := o_y1 - 64; else v_dl := (others => '0'); end if;
            o_y2 <= o_y1 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            o_y3 <= o_y2; o_u3 <= o_u2; o_v3 <= o_v2;
            if av(23) = '1' then
                o_y4 <= o_y3; o_u4 <= o_u3; o_v4 <= o_v3;
            else
                o_y4 <= to_unsigned(64, 10); o_u4 <= to_unsigned(512, 10); o_v4 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(o_y4);
    data_out.u       <= std_logic_vector(o_u4);
    data_out.v       <= std_logic_vector(o_v4);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= av(C_LAT);

end architecture shadowbox;
