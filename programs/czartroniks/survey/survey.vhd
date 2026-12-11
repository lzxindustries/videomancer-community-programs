-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Survey v0.1.0 -- Patchbay: the camera read as height and drawn as a shaded survey map.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.survey_pkg.all;
use work.all;

architecture survey of program_top is
    constant C_LAT : integer := 40;     -- the picture's pipeline: display pixel x leaves at e_c = x + C_LAT
    -- output syncs (= processing_delay_clks): display pixel 0 starts 4 clocks after the source's first active
    -- pixel (the generated avid), so the syncs wait 4 more and the picture fills the source's window exactly; an
    -- even shift keeps the hsync -> avid parity
    constant C_SLAT : integer := C_LAT + 4;

    function f_cls(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(0, 3);
            when 4          => return to_unsigned(1, 3);
            when 8          => return to_unsigned(2, 3);
            when 12         => return to_unsigned(3, 3);
            when 5 | 6 | 14 => return to_unsigned(4, 3);
            when 1 | 2 | 10 => return to_unsigned(5, 3);
            when others     => return to_unsigned(6, 3);
        end case;
    end function;

    -- k == 0 (mod 5) for a signed band index: k = -128 s + 64 c + 16 a + b == 2 s + 4 c + a + b (mod 5)
    function f_m5(k : signed(7 downto 0)) return std_logic is
        variable v : unsigned(4 downto 0);
    begin
        v := resize(unsigned(k(3 downto 0)), 5) + resize(unsigned(k(5 downto 4)), 5)
             + shift_left(resize(unsigned(k(6 downto 6)), 5), 2) + shift_left(resize(unsigned(k(7 downto 7)), 5), 1);
        case to_integer(v) is
            when 0 | 5 | 10 | 15 | 20 => return '1';
            when others => return '0';
        end case;
    end function;

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- [A] timing / zone / width / height / generated avid
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_clr  : unsigned(2 downto 0) := to_unsigned(6, 3);
    signal s_cls  : unsigned(2 downto 0) := to_unsigned(6, 3);
    signal s_cb   : unsigned(2 downto 0) := to_unsigned(7, 3);     -- class + 1: the ROM block
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_lcnt, s_hm : unsigned(10 downto 0) := (others => '0');
    signal s_h    : unsigned(10 downto 0) := to_unsigned(1080, 11);
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';
    signal av : std_logic_vector(0 to C_LAT) := (others => '0');

    -- [B] switches and the stepped knob (field latched)
    signal s_dark, s_hach, s_wlin, s_nogr, s_src : std_logic := '0';
    signal s_mapr, s_map : unsigned(1 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [C] the per-field engine
    constant OP_LD   : std_logic_vector(3 downto 0) := x"0";
    constant OP_ADD  : std_logic_vector(3 downto 0) := x"1";
    constant OP_SUB  : std_logic_vector(3 downto 0) := x"2";
    constant OP_MUL  : std_logic_vector(3 downto 0) := x"3";
    constant OP_ST   : std_logic_vector(3 downto 0) := x"8";
    constant OP_IN   : std_logic_vector(3 downto 0) := x"9";
    constant OP_OUT  : std_logic_vector(3 downto 0) := x"A";
    constant OP_SHR  : std_logic_vector(3 downto 0) := x"B";
    constant OP_SKIP : std_logic_vector(3 downto 0) := x"C";
    constant OP_JMP  : std_logic_vector(3 downto 0) := x"D";
    constant OP_CALL : std_logic_vector(3 downto 0) := x"E";
    constant OP_SPC  : std_logic_vector(3 downto 0) := x"F";      -- 0 return, 1 halt
    signal rf_ram : t_c_sv_rfi := C_SV_RFI;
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
    signal e_adr : unsigned(7 downto 0) := (others => '0');
    -- the height range of the field just drawn
    signal a_tmn, a_tmx, k_tmn, k_tmx : signed(17 downto 0) := (others => '0');
    -- the field's constants (OUT targets)
    signal c_h1   : unsigned(13 downto 0) := to_unsigned(128, 14);
    signal c_h2   : unsigned(13 downto 0) := to_unsigned(832, 14);
    signal c_h3   : unsigned(13 downto 0) := to_unsigned(1472, 14);
    signal c_gc   : unsigned(15 downto 0) := to_unsigned(2597, 16);   -- (power-up = the first run's defaults)
    signal c_gh   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal c_noff : signed(20 downto 0) := to_signed(0, 21);         -- -OFF
    signal c_sea  : signed(17 downto 0) := to_signed(25089, 18);
    signal c_n16  : unsigned(9 downto 0) := to_unsigned(347, 10);
    signal c_ng7  : unsigned(6 downto 0) := to_unsigned(22, 7);
    signal c_kl   : unsigned(11 downto 0) := to_unsigned(306, 12);
    signal c_ks   : unsigned(11 downto 0) := to_unsigned(493, 12);
    signal c_cx   : signed(11 downto 0) := to_signed(353, 12);
    signal c_cy   : signed(11 downto 0) := to_signed(351, 12);
    signal c_al   : signed(10 downto 0) := to_signed(-192, 11);
    signal c_au   : signed(10 downto 0) := to_signed(128, 11);
    signal c_ph   : unsigned(5 downto 0) := (others => '0');
    signal c_slw  : unsigned(13 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [S] source path (source timing): cells, slew unit, multiplier, terrain unit, tone lines
    signal s_lin  : unsigned(7 downto 0) := (others => '0');
    signal s_lav  : std_logic := '0';
    signal s_wcol : unsigned(10 downto 0) := (others => '0');
    signal s_lcell : unsigned(7 downto 0) := (others => '0');
    signal cq     : unsigned(2 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal vw, fw : std_logic_vector(1 to 4) := (others => '0');
    signal ci1, ci2 : unsigned(7 downto 0) := (others => '0');
    signal s_fl, s_fln : std_logic := '1';
    signal s_lp, s_lpn : std_logic := '0';
    type t_st is array (0 to 255) of std_logic_vector(31 downto 0);
    signal st_ram : t_st := (others => (others => '0'));
    attribute no_rw_check of st_ram : signal is true;
    signal st_q, st_f : std_logic_vector(31 downto 0) := (others => '0');
    signal st_ra  : unsigned(7 downto 0) := (others => '0');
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
    -- camera x, multiplier, height
    signal s_xpp, s_xq : unsigned(12 downto 0) := (others => '0');
    signal a_xmn  : unsigned(12 downto 0) := (others => '1');     -- the field's camera minimum (running)
    signal k_xmn  : unsigned(12 downto 0) := (others => '0');     -- (the last field's: none at power-up)
    signal m_a    : unsigned(12 downto 0) := (others => '0');
    signal m_n    : unsigned(3 downto 0) := (others => '0');
    signal m_j, p_j : unsigned(2 downto 0) := "100";
    signal m_pp   : unsigned(16 downto 0) := (others => '0');
    signal m_acc  : signed(29 downto 0) := (others => '0');
    signal s_p2   : signed(29 downto 0) := (others => '0');
    signal s_t    : unsigned(15 downto 0) := (others => '0');
    signal s_tv   : signed(17 downto 0) := (others => '0');
    -- tone lines: source line m writes line RAM (m mod 2) (and the first-line store on line 0)
    type t_tl is array (0 to 255) of std_logic_vector(15 downto 0);
    signal tl0_ram, tl1_ram, fl_ram : t_tl := (others => (others => '0'));
    attribute no_rw_check of tl0_ram : signal is true;
    attribute no_rw_check of tl1_ram : signal is true;
    attribute no_rw_check of fl_ram : signal is true;
    signal tl_wd  : std_logic_vector(15 downto 0) := (others => '0');
    signal tl_wa  : unsigned(7 downto 0) := (others => '0');
    signal tl0_we, tl1_we, fl_we : std_logic := '0';
    signal d_ra   : unsigned(7 downto 0) := (others => '0');
    signal tl0_q, tl1_q, fl_q : std_logic_vector(15 downto 0) := (others => '0');
    -- terrain unit: 8 phase DDAs (P cell, L line, F field) in one RAM, one sine ROM, one 8 x 8 product
    type t_tp is array (0 to 255) of std_logic_vector(15 downto 0);
    function f_tpi return t_tp is
        variable v : t_tp := (others => (others => '0'));
    begin
        for i in 0 to 31 loop v(i) := C_SV_TPI(i); end loop;
        return v;
    end function;
    signal tp_ram : t_tp := f_tpi;
    attribute no_rw_check of tp_ram : signal is true;
    signal tp_q, tp_f, tp_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal tp_ra, tp_wa : unsigned(4 downto 0) := (others => '0');
    signal tp_we : std_logic := '0';
    signal er_a  : unsigned(7 downto 0) := (others => '0');
    signal er_q, er_f : std_logic_vector(15 downto 0) := (others => '0');
    signal tu_md : unsigned(1 downto 0) := "00";       -- 0 idle, 1 line, 2 field
    signal tu_n  : unsigned(4 downto 0) := (others => '0');
    signal tu_wt : unsigned(4 downto 0) := (others => '0');
    signal tu_lav : std_logic := '0';
    type t_tag is record
        we, add, sn : std_logic;
        dst : unsigned(4 downto 0);
        i   : unsigned(2 downto 0);
    end record;
    constant C_TAG0 : t_tag := ('0', '0', '0', (others => '0'), (others => '0'));
    type t_tags is array (1 to 6) of t_tag;
    signal tg : t_tags := (others => C_TAG0);
    signal sn_a  : unsigned(8 downto 0) := (others => '0');
    signal sn_q, sn_f, sn_p : std_logic_vector(7 downto 0) := (others => '0');
    signal o_pr  : signed(15 downto 0) := (others => '0');
    signal o_k   : unsigned(1 downto 0) := (others => '0');
    signal o_v   : std_logic := '0';
    signal b_acc : signed(16 downto 0) := (others => '0');
    signal b_o0  : signed(15 downto 0) := (others => '0');
    signal s_base, s_osc : unsigned(12 downto 0) := to_unsigned(4096, 13);    -- (x 8 scale)
    signal s_av   : unsigned(15 downto 0) := (others => '0');      -- the line above's tone, cell c (display port)

    ---------------------------------------------------------------------------
    -- [D] display cell engine (generated timing): per 8-px cell of the line above, band position, hill shading
    -- (the sun dot product), line widths and the waterline index on one serial multiplier (17 x 8-bit digits,
    -- eight digits a cell); lerped to pixels
    signal e_c    : unsigned(11 downto 0) := (others => '1');      -- clocks since g_start (saturating)
    signal o_line : unsigned(10 downto 0) := (others => '0');
    signal d_sel, d_first : std_logic := '0';
    signal d_l0, d_l01 : std_logic := '1';
    signal d_hrow : std_logic := '0';
    signal d_last : unsigned(7 downto 0) := to_unsigned(239, 8);
    signal aw0, aw1, aw2, bw1, bw2 : unsigned(15 downto 0) := (others => '0');
    signal q_dx   : signed(11 downto 0) := (others => '0');     -- slopes and height above sea, halved / quartered
    signal q_dy   : signed(12 downto 0) := (others => '0');
    signal q_kr   : signed(13 downto 0) := (others => '0');
    signal q_ax, q_ay : unsigned(11 downto 0) := (others => '0');
    signal q_m    : unsigned(12 downto 0) := (others => '0');
    signal q_hb   : unsigned(2 downto 0) := (others => '0');
    signal q_hs   : std_logic := '0';
    signal mu_a   : signed(13 downto 0) := (others => '0');
    signal mu_d   : signed(6 downto 0) := (others => '0');
    signal mu_p   : signed(20 downto 0) := (others => '0');
    signal mu_acc : signed(20 downto 0) := (others => '0');
    signal q_g    : unsigned(11 downto 0) := (others => '0');
    signal n_kf, c_kf : signed(19 downto 0) := (others => '0');
    signal n_a, c_a : signed(10 downto 0) := (others => '0');
    signal c_w    : unsigned(8 downto 0) := (others => '0');
    signal n_gw, s_gw : unsigned(7 downto 0) := (others => '0');
    signal s_g    : unsigned(11 downto 0) := (others => '0');
    signal s_g3   : unsigned(12 downto 0) := (others => '0');
    signal wl_a   : unsigned(7 downto 0) := (others => '0');
    signal wl_q, wl_f : std_logic_vector(15 downto 0) := (others => '0');
    signal l_kf   : signed(22 downto 0) := (others => '0');
    signal l_dk   : signed(20 downto 0) := (others => '0');
    signal l_a    : signed(13 downto 0) := (others => '0');
    signal l_da   : signed(11 downto 0) := (others => '0');
    signal l_w    : signed(12 downto 0) := (others => '0');
    signal l_dw   : signed(9 downto 0) := (others => '0');
    type t_hc is array (0 to 255) of std_logic_vector(7 downto 0);
    signal hc_ram : t_hc := (others => (others => '0'));
    attribute no_rw_check of hc_ram : signal is true;
    signal hc_wa, hc_ra : unsigned(7 downto 0) := (others => '0');
    signal hc_wd, hc_q, hc_f : std_logic_vector(7 downto 0) := (others => '0');
    signal hc_we  : std_logic := '0';
    signal ha_a   : unsigned(10 downto 0) := (others => '0');
    signal ha_q, ha_f : std_logic_vector(1 downto 0) := (others => '0');
    -- the field's tint table: (side, band) -> tint step (2k + 1) K >> 8, rebuilt in 128 clocks after each
    -- engine run (vblank); read every clock by the pixel path
    type t_tt is array (0 to 127) of std_logic_vector(7 downto 0);
    signal tt_ram : t_tt := (others => (others => '0'));
    attribute no_rw_check of tt_ram : signal is true;
    signal tt_n   : unsigned(7 downto 0) := (others => '1');
    signal tt_t   : unsigned(19 downto 0) := (others => '0');
    signal tt_wa  : unsigned(6 downto 0) := (others => '0');
    signal tt_wd  : std_logic_vector(7 downto 0) := (others => '0');
    signal tt_we  : std_logic := '0';
    signal tt_q   : std_logic_vector(7 downto 0) := (others => '0');
    signal e_rund : std_logic := '0';
    -- [P] pixel path (register pK_ holds the pixel whose avid is av(K))
    signal p24_d  : unsigned(11 downto 0) := (others => '0');
    signal p24_kn : signed(7 downto 0) := (others => '0');
    signal p24_land : std_logic := '0';
    signal p24_fm : unsigned(1 downto 0) := (others => '0');
    signal p24_dw, p24_nw : unsigned(4 downto 0) := (others => '0');
    signal p24_ta : unsigned(6 downto 0) := (others => '0');
    signal p24_a, p25_a, p26_a, p27_a : signed(10 downto 0) := (others => '0');
    signal p25_cl, p25_wl, p25_ck : unsigned(2 downto 0) := (others => '0');
    signal p25_fm : unsigned(1 downto 0) := (others => '0');
    signal p25_land : std_logic := '0';
    type t_u3a is array (26 to 27) of unsigned(2 downto 0);
    signal pcl, pwl, pck : t_u3a := (others => (others => '0'));
    type t_u2a is array (26 to 27) of unsigned(1 downto 0);
    signal pfm : t_u2a := (others => (others => '0'));
    signal pland : std_logic_vector(26 to 27) := (others => '0');
    signal pal_a  : unsigned(7 downto 0) := (others => '0');
    signal pal_q, pal_f : std_logic_vector(31 downto 0) := (others => '0');
    signal p28_ok, p28_oa : unsigned(2 downto 0) := (others => '0');
    signal p28_al : unsigned(7 downto 0) := (others => '0');
    signal p28_dk : std_logic := '0';
    type t_u3b is array (29 to 32) of unsigned(2 downto 0);
    signal poa : t_u3b := (others => (others => '0'));
    signal ovc_a  : unsigned(7 downto 0) := (others => '0');
    signal ovc_q, ovc_f : std_logic_vector(15 downto 0) := (others => '0');
    signal p29_y, p30_y : unsigned(9 downto 0) := (others => '0');
    signal p29_by : signed(8 downto 0) := (others => '0');
    signal p29_c, p30_c, p30_cs : signed(10 downto 0) := (others => '0');
    signal p29_ay : unsigned(5 downto 0) := (others => '0');
    signal p29_n  : unsigned(1 downto 0) := (others => '0');
    signal p29_ph, p30_ph : std_logic := '0';
    signal p30_py : signed(15 downto 0) := (others => '0');
    signal p31_y  : unsigned(9 downto 0) := (others => '0');
    signal hu, hv : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p32_y, p32_my, p32_oy : unsigned(9 downto 0) := (others => '0');
    signal p32_u, p32_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p33_y, p34_y, c_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    -- graticule, border, hachure coordinates
    signal gr_yb  : unsigned(15 downto 0) := (others => '0');
    signal gr_x, gr_xp : unsigned(15 downto 0) := (others => '0');
    signal p26_gl, p27_gl : unsigned(1 downto 0) := (others => '0');
    signal bd_x, bd_xr : unsigned(11 downto 0) := (others => '0');
    signal bd_ye  : unsigned(5 downto 0) := (others => '0');
    signal p25_e  : unsigned(5 downto 0) := (others => '0');
    signal p25_sd : std_logic := '0';
    signal p26_bd, p27_bd : unsigned(1 downto 0) := (others => '0');   -- 0 none, 1 paper, 2 ink
    signal hx     : unsigned(11 downto 0) := (others => '0');
    signal hy     : unsigned(3 downto 0) := (others => '0');
    type t_u4a is array (21 to 23) of unsigned(3 downto 0);
    signal phx : t_u4a := (others => (others => '0'));
    signal px0 : std_logic_vector(24 to 26) := (others => '0');
    signal p27_hb : std_logic := '0';
    -- syncs: a 64-entry ring in block RAM
    signal sy_wp, sy_rp : unsigned(5 downto 0) := (others => '0');
    type t_sy is array (0 to 63) of std_logic_vector(3 downto 0);
    signal sy_ram : t_sy := (others => "1111");
    attribute no_rw_check of sy_ram : signal is true;
    signal sy_q, sy_f : std_logic_vector(3 downto 0) := "1111";

    -- [F] output conditioning
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal yd : t_u10(1 to 2) := (others => to_unsigned(64, 10));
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
    p_erom : process(clk)
    begin
        if rising_edge(clk) then
            er_q <= C_SV_EROM(to_integer(er_a));
            er_f <= er_q;
        end if;
    end process p_erom;

    p_sin : process(clk)
    begin
        if rising_edge(clk) then
            sn_q <= C_SV_SIN(to_integer(sn_a));
            sn_f <= sn_q;
        end if;
    end process p_sin;

    p_tpram : process(clk)
    begin
        if rising_edge(clk) then
            tp_q <= tp_ram(to_integer(tp_ra));
            if tp_we = '1' then tp_ram(to_integer(tp_wa)) <= tp_wd; end if;
            tp_f <= tp_q;
        end if;
    end process p_tpram;

    p_stram : process(clk)
    begin
        if rising_edge(clk) then
            st_q <= st_ram(to_integer(st_ra));
            if cq = 0 and vw(2) = '1' then      -- (V1', V2' of cell ci2: clock 0 of its window)
                st_ram(to_integer(ci2)) <= std_logic_vector(s_v1n) & std_logic_vector(su_o);
            end if;
        end if;
    end process p_stram;

    p_tl0 : process(clk)
    begin
        if rising_edge(clk) then
            tl0_q <= tl0_ram(to_integer(d_ra));
            if tl0_we = '1' then tl0_ram(to_integer(tl_wa)) <= tl_wd; end if;
        end if;
    end process p_tl0;

    p_tl1 : process(clk)
    begin
        if rising_edge(clk) then
            tl1_q <= tl1_ram(to_integer(d_ra));
            if tl1_we = '1' then tl1_ram(to_integer(tl_wa)) <= tl_wd; end if;
        end if;
    end process p_tl1;

    p_fl : process(clk)
    begin
        if rising_edge(clk) then
            fl_q <= fl_ram(to_integer(d_ra));
            if fl_we = '1' then fl_ram(to_integer(tl_wa)) <= tl_wd; end if;
        end if;
    end process p_fl;

    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= cring(to_integer(s_dr));
            cring(to_integer(s_dp)) <= std_logic_vector(p32_u(9 downto 2)) & std_logic_vector(p32_v(9 downto 2));
            s_fa <= s_qa;
        end if;
    end process p_cring;

    ---------------------------------------------------------------------------
    -- [A] TIMING, ZONE, WIDTH, HEIGHT, SWITCHES, STEPPED KNOB
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable vk : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_clr <= f_cls(s_tid);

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

            -- line width (the longest line of the field) and height (active lines, counted on the lines)
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            if s_zgo = '1' then
                s_lcnt <= (others => '0');
            elsif data_in.avid = '1' and s_avq = '0' then
                s_lcnt <= s_lcnt + 1; s_hm <= s_lcnt + 1;
            end if;

            -- K4 Map: 4 zones, a new zone only 8 counts inside it, except at the two ends; a register value
            -- under 4 is the labelled default's INDEX (written at program load)
            vk := unsigned(registers_in(3));
            if vk < 4 then
                s_mapr <= vk(1 downto 0);
            elsif (vk(7 downto 0) >= 8 and vk(7 downto 0) <= 247) or (vk(9 downto 8) = "00" and vk(7 downto 0) < 8)
               or (vk(9 downto 8) = "11" and vk(7 downto 0) > 247) then
                s_mapr <= vk(9 downto 8);
            end if;

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_h <= s_hm;
                s_dark <= registers_in(6)(0);
                s_hach <= registers_in(6)(1);
                s_wlin <= registers_in(6)(2);
                s_nogr <= registers_in(6)(3);
                s_src  <= registers_in(6)(4);
                s_map  <= s_mapr;
                s_cls  <= s_clr;
            end if;
            g_wm1 <= s_w - 1;
            s_cb <= s_cls + 1;
            c_slw <= C_SV_SLW(to_integer(s_cls));

            av(1 to C_LAT) <= av(0 to C_LAT - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    ---------------------------------------------------------------------------
    -- [C] THE PER-FIELD ENGINE (Hardline flute's, as kikuchi / shadowbox).  Started at every zone start from
    -- address 0; three clocks per micro-op, serial multiply (18 steps) and shift.  ACC = 37 bits; MUL =
    -- ACC(17:0) x operand(17:0), both signed.  OUT n latches ACC into constant n.
    ---------------------------------------------------------------------------
    with e_irf(3 downto 0) select w_in <=
        signed(resize(s_cls, 18))                       when x"8",
        signed(resize(s_map, 18))                       when x"A",
        resize(signed(er_f), 18)                        when x"B",     -- EROM at e_adr (vblank: the unit is idle)
        k_tmn                                           when x"E",
        k_tmx                                           when x"F",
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
                            when OP_IN   => e_b <= resize(w_in, 37);
                            when OP_MUL  => e_b <= shift_left(resize(signed(rf_q(17 downto 0)), 37), 18);
                            when others  => null;      -- (no immediates: constants live in the register file)
                        end case;
                        if v_op = OP_LD or v_op = OP_IN then
                            e_acc <= (others => '0');
                        elsif v_op = OP_MUL then
                            e_acc(36 downto 18) <= (others => '0');
                        end if;
                        if v_op = OP_MUL then e_cnt <= to_unsigned(17, 5);
                        elsif v_op = OP_SHR then e_cnt <= unsigned(v_arg(4 downto 0)) - 1; end if;
                        case v_arg(2 downto 0) is
                            when "000"  => v_cond := e_acc(36);
                            when "001"  => v_cond := s_src;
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
                            when OP_LD | OP_ADD | OP_IN => x_gate <= '1';
                            when OP_SUB => x_gate <= '1'; x_subr <= '1';
                            when OP_MUL => x_mul <= '1'; x_shift <= '1'; x_gate <= e_acc(0);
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
                e_ir <= C_SV_UC(to_integer(e_pc(8 downto 0)));
            end if;

            -- the height range of the field just drawn
            if s_zgo = '1' then
                k_tmn <= a_tmn; k_tmx <= a_tmx;
            end if;

            -- OUT: the field's constants
            if e_out = '1' then
                case to_integer(unsigned(e_irf(3 downto 0))) is
                    when 0  => e_adr <= unsigned(e_acc(7 downto 0));
                    when 1  => c_h1  <= unsigned(e_acc(13 downto 0));
                    when 2  => c_h2  <= unsigned(e_acc(13 downto 0));
                    when 3  => c_h3  <= unsigned(e_acc(13 downto 0));
                    when 4  => c_gc  <= unsigned(e_acc(15 downto 0));
                    when 5  => c_gh  <= unsigned(e_acc(11 downto 0));
                    when 6  => c_noff <= e_acc(20 downto 0);
                    when 7  => c_sea <= e_acc(17 downto 0);
                    when 8  => c_n16 <= unsigned(e_acc(9 downto 0));
                    when 9  => c_ng7 <= unsigned(e_acc(6 downto 0));
                    when 10 => c_kl  <= unsigned(e_acc(11 downto 0));
                    when 11 => c_ks  <= unsigned(e_acc(11 downto 0));
                    when 12 => c_cx  <= e_acc(11 downto 0);
                    when 13 => c_cy  <= e_acc(11 downto 0);
                    when 14 => c_al  <= e_acc(10 downto 0); c_au <= e_acc(26 downto 16);
                    when others => c_ph <= unsigned(e_acc(5 downto 0));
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
    -- 8 clocks in which stage 1 holds cell c.  Cell c, by clock n after the start of window c:
    --   terrain unit: phase i read at n = i, sine at i + 5, octave products at 8, 10, 12, 14, base at 16
    --   slew unit (issue -> result 4 clocks later):  8 V1 += b (sum8 x 32 - V1)   12 V2 += b (V1' - V2)
    --                                               26 H1 += a (h - H1)          30 H2 += a (H1' - H2)
    --   16 store write, x'' = V2' >> 3 (S7 Dark high: 8191 - x'')
    --   multiplier (13 x 12 / 13 x 16, a nibble a clock): 16 .. 18 base x GH, 19 .. 22 x'' (Osc: osc x 8) x GC
    --   21 base product - OFF;  25 h = clamp((P1 + P2 - OFF) >> 8), the field's height range;  35 tone line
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
        variable v_p   : signed(30 downto 0);
        variable v_tg2 : t_tag;
        variable v_b, v_sh : signed(16 downto 0);
        variable v_14  : signed(13 downto 0);
        variable v_ma  : signed(29 downto 0);
        variable v_xd  : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- stage 1: (Y >> 2) - 64, the cell index, the cell phase
            v_l := unsigned(data_in.y(9 downto 2));
            if v_l > 64 then s_lin <= v_l - 64; else s_lin <= (others => '0'); end if;
            s_lav   <= data_in.avid;
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then s_wcol <= s_wcol + 1; else s_wcol <= (others => '0'); end if;
            if s_zone = '1' then
                s_fln <= '1'; s_lpn <= '0';
            end if;
            if data_in.avid = '1' and s_lav = '0' then      -- (after the zone: the first line's step wins)
                cq <= (others => '0');
                s_fl <= s_fln; s_fln <= '0';
                s_lp <= s_lpn; s_lpn <= not s_lpn;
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
                when 3 =>                         -- tone pole: T' = T(line above) + b (H2' - T(line above))
                    v_tg := s_h2; v_sx := s_av;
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

            -- (the store is written at clock 0 in p_stram); the camera x'' = V2' >> 3 (S7 Dark high: flipped)
            if cq = 0 then
                if s_src = '1' then s_xpp <= s_osc;
                elsif s_dark = '1' then s_xpp <= not su_o(15 downto 3);
                else s_xpp <= su_o(15 downto 3); end if;
            end if;
            -- the camera (Osc) term above the last field's minimum: a flat or bright picture adds no offset, so the
            -- height auto-range arithmetic stays in range (and noise on a flat picture stays flat)
            if s_zgo = '1' then
                k_xmn <= a_xmn; a_xmn <= (others => '1');
            elsif cq = 1 and vw(2) = '1' and s_xpp < a_xmn then
                a_xmn <= s_xpp;
            end if;
            if cq = 1 then        -- (one subtractor: its borrow is the compare)
                v_xd := ('0' & s_xpp) - ('0' & k_xmn);
                if v_xd(13) = '1' then s_xq <= (others => '0'); else s_xq <= v_xd(12 downto 0); end if;
            end if;

            -- multiplier: a nibble a clock, most significant first (base x GH issued at 0 .. 2, camera / Osc x
            -- GC at 3 .. 6), product of the registered nibble, acc = 16 acc + product (one adder)
            case to_integer(cq) is
                when 0 => m_a <= s_base; m_n <= c_gh(11 downto 8); m_j <= "000";
                when 1 => m_n <= c_gh(7 downto 4); m_j <= "001";
                when 2 => m_n <= c_gh(3 downto 0); m_j <= "001";
                when 3 => m_a <= s_xq; m_n <= c_gc(15 downto 12); m_j <= "010";
                when 4 => m_n <= c_gc(11 downto 8); m_j <= "001";
                when 5 => m_n <= c_gc(7 downto 4); m_j <= "001";
                when 6 => m_n <= c_gc(3 downto 0); m_j <= "001";
                when others => m_j <= "100";
            end case;
            m_pp <= m_a * m_n;
            p_j <= m_j;
            -- (the base product starts from -OFF: after its two shifts it carries -256 OFF)
            if p_j(2) = '0' then
                if p_j(0) = '1' then v_ma := shift_left(m_acc, 4);
                elsif p_j(1) = '0' then v_ma := resize(c_noff, 30);
                else v_ma := (others => '0'); end if;
                m_acc <= v_ma + signed(resize(m_pp, 30));
            end if;
            if cq = 5 then s_p2 <= m_acc; end if;
            -- h = clamp((P1 + P2 - OFF 256) >> 8, 0, 65535); the field's range of (P1 + P2 - OFF 256) >> 10
            if cq = 1 then
                v_p := resize(m_acc, 31) + resize(s_p2, 31);
                if v_p < 0 then s_t <= (others => '0');
                elsif v_p(30 downto 24) /= "0000000" then s_t <= (others => '1');
                else s_t <= unsigned(v_p(23 downto 8)); end if;
                if v_p(30) = '0' and v_p(29 downto 27) /= "000" then s_tv <= to_signed(131071, 18);
                elsif v_p(30) = '1' and v_p(29 downto 27) /= "111" then s_tv <= to_signed(-131072, 18);
                else s_tv <= v_p(27 downto 10); end if;
            end if;
            if s_zgo = '1' then
                a_tmn <= to_signed(131071, 18); a_tmx <= to_signed(-131072, 18);
            elsif cq = 2 and vw(3) = '1' then
                if s_tv < a_tmn then a_tmn <= s_tv; end if;
                if s_tv > a_tmx then a_tmx <= s_tv; end if;
            end if;

            -- tone line write: T' of cell c at clock 39 (cq 7 of window c + 4); address = cell (reset at cell 0)
            if cq = 7 then
                tl0_we <= vw(4) and not s_lp; tl1_we <= vw(4) and s_lp; fl_we <= vw(4) and s_fl;
                tl_wd <= std_logic_vector(su_o);
                if fw(4) = '1' then tl_wa <= (others => '0'); else tl_wa <= tl_wa + 1; end if;
            else
                tl0_we <= '0'; tl1_we <= '0'; fl_we <= '0';
            end if;

            ------------------------------------------------------------------
            -- terrain unit.  One op a clock: a phase register (P cell, L line, F field) += a step from the ROM
            -- (class block: A per cell, B per line, E field offset, D drift), written back 4 clocks later.
            --   cell (window c, cq = i):  P_i += A_i, and the sine of P_i (octaves 2 .. 4 warped by the octave
            --                             below in the previous cell)
            --   line end (avid fall + 8): L_i += B_i, then P_i := L_i
            --   field start (zone):       F_i += D_i, then L_i := F_i + E_i, P_i := F_i + E_i
            tu_lav <= s_lav;
            v_tg2 := C_TAG0;
            if s_lav = '1' then
                tp_ra <= "00" & cq; er_a <= s_cb & "00" & cq;
                v_tg2 := ('1', '1', '1', "00" & cq, cq);
                tu_md <= "00";
            elsif tu_md /= "00" then
                tu_n <= tu_n + 1;
                if tu_md = "01" then              -- line: 0 .. 7 L += B, 8 .. 15 P := L
                    tp_ra <= "01" & tu_n(2 downto 0);
                    er_a <= s_cb & "01" & tu_n(2 downto 0);
                    if tu_n(3) = '0' then v_tg2 := ('1', '1', '0', "01" & tu_n(2 downto 0), "000");
                    else v_tg2 := ('1', '0', '0', "00" & tu_n(2 downto 0), "000"); end if;
                    if tu_n = 15 then tu_md <= "00"; end if;
                else                              -- field: 0 .. 7 F += D, 8 .. 15 L := F + E, 16 .. 23 P := F + E
                    tp_ra <= "10" & tu_n(2 downto 0);
                    if tu_n(4 downto 3) = "00" then
                        er_a <= s_cb & "11" & tu_n(2 downto 0);
                        v_tg2 := ('1', '1', '0', "10" & tu_n(2 downto 0), "000");
                    elsif tu_n(4 downto 3) = "01" then
                        er_a <= s_cb & "10" & tu_n(2 downto 0);
                        v_tg2 := ('1', '1', '0', "01" & tu_n(2 downto 0), "000");
                    else
                        er_a <= s_cb & "10" & tu_n(2 downto 0);
                        v_tg2 := ('1', '1', '0', "00" & tu_n(2 downto 0), "000");
                    end if;
                    if tu_n = 23 then tu_md <= "00"; end if;
                end if;
            elsif s_zgo = '1' then
                tu_md <= "10"; tu_n <= (others => '0');
            elsif tu_lav = '1' then               -- (s_lav just fell: the line's last cell op is issued)
                tu_wt <= to_unsigned(1, 5);
            elsif tu_wt /= 0 then
                tu_wt <= tu_wt + 1;
                if tu_wt = 8 then tu_md <= "01"; tu_n <= (others => '0'); tu_wt <= (others => '0'); end if;
            end if;
            -- (idle, i.e. the vblank zone once the field step is done: the engine reads EROM at its ADR)
            if s_lav = '0' and tu_md = "00" then er_a <= e_adr; end if;
            tg(1) <= v_tg2;
            for k in 2 to 6 loop tg(k) <= tg(k - 1); end loop;
            -- (tg(3): the op's phase / step in the fabric copies tp_f / er_f)
            if tg(3).add = '1' then
                tp_wd <= std_logic_vector(unsigned(tp_f) + unsigned(er_f));
            else
                tp_wd <= tp_f;
            end if;
            tp_wa <= tg(3).dst; tp_we <= tg(3).we;
            -- sine address: the phase's top 9 bits (the octave warp is cut: spec cut order 4)
            sn_a <= unsigned(tp_f(15 downto 7));
            -- (tg(6): the op's sine in the fabric copy sn_f; pairs: odd i completes octave i / 2)
            if tg(6).sn = '1' then
                sn_p <= sn_f;
                if tg(6).i(0) = '1' then
                    o_pr <= shift_left(resize(signed(sn_p(5 downto 0)) * signed(sn_f(5 downto 0)), 16), 4);
                    o_k <= tg(6).i(2 downto 1); o_v <= '1';
                else
                    o_v <= '0';
                end if;
            else
                o_v <= '0';
            end if;
            -- weighted sum base = o0 + o1/2 + o2/4 + o3/8 (one adder); octave 0 kept for the osc weighting
            if o_v = '1' then
                case to_integer(o_k) is
                    when 0      => v_b := (others => '0'); v_sh := resize(o_pr, 17);
                    when 1      => v_b := b_acc; v_sh := resize(shift_right(o_pr, 1), 17);
                    when 2      => v_b := b_acc; v_sh := resize(shift_right(o_pr, 2), 17);
                    when others => v_b := b_acc; v_sh := resize(shift_right(o_pr, 3), 17);
                end case;
                b_acc <= v_b + v_sh;
                if o_k = 0 then b_o0 <= o_pr; end if;
            end if;
            -- base and osc of cell c at clock 16 (cq 0 of window c + 2); osc = o1 - o0/2 + o2/2 + o3/4
            -- = 2 base - 2.5 o0
            if cq = 7 then
                v_14 := to_signed(4096, 14) + resize(shift_right(b_acc, 3), 14);
                s_base <= unsigned(v_14(12 downto 0));
                v_b := b_acc - resize(b_o0, 17) - resize(shift_right(b_o0, 2), 17);
                v_14 := to_signed(4096, 14) + resize(shift_right(v_b, 3), 14);
                s_osc <= unsigned(v_14(12 downto 0));
            end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [D] display ROMs / RAMs (registered reads, fabric copies)
    ---------------------------------------------------------------------------
    p_drom : process(clk)
    begin
        if rising_edge(clk) then
            wl_q  <= C_SV_WL(to_integer(wl_a));   wl_f  <= wl_q;
            ha_q  <= C_SV_HA(to_integer(ha_a));   ha_f  <= ha_q;
            pal_q <= C_SV_PAL(to_integer(pal_a)); pal_f <= pal_q;
            ovc_q <= C_SV_OVC(to_integer(ovc_a)); ovc_f <= ovc_q;
        end if;
    end process p_drom;

    p_hcram : process(clk)
    begin
        if rising_edge(clk) then
            hc_q <= hc_ram(to_integer(hc_ra));
            if hc_we = '1' then hc_ram(to_integer(hc_wa)) <= hc_wd; end if;
            hc_f <= hc_q;
        end if;
    end process p_hcram;

    p_ttram : process(clk)
    begin
        if rising_edge(clk) then
            tt_q <= tt_ram(to_integer(p24_ta));
            if tt_we = '1' then tt_ram(to_integer(tt_wa)) <= tt_wd; end if;
        end if;
    end process p_ttram;

    -- tint table writer: when the engine halts, 64 land entries ((2k + 1) KL >> 8) then 64 sea entries (KS),
    -- clamped to 31, by accumulation
    p_tt : process(clk)
        variable v_k : unsigned(11 downto 0);
        variable v_t : unsigned(19 downto 0);
    begin
        if rising_edge(clk) then
            e_rund <= e_run;
            if e_rund = '1' and e_run = '0' then
                tt_n <= (others => '0');
            elsif tt_n(7) = '0' then
                tt_n <= tt_n + 1;
            end if;
            if tt_n(6) = '0' then v_k := c_kl; else v_k := c_ks; end if;
            if tt_n(5 downto 0) = "000000" then v_t := resize(v_k, 20);
            else v_t := tt_t + shift_left(resize(v_k, 20), 1); end if;
            tt_t <= v_t;
            tt_wa <= tt_n(6 downto 0);
            if v_t(19 downto 13) /= "0000000" then tt_wd <= "00011111";
            else tt_wd <= "000" & std_logic_vector(v_t(12 downto 8)); end if;
            tt_we <= not tt_n(7);
        end if;
    end process p_tt;

    -- syncs: written every clock, read C_SLAT - 3 back; with the EBR and fabric registers = C_SLAT clocks
    p_sync : process(clk)
    begin
        if rising_edge(clk) then
            sy_wp <= sy_wp + 1;
            sy_rp <= sy_wp - to_unsigned(C_SLAT - 3, 6);
            sy_ram(to_integer(sy_wp)) <= '1' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            sy_q <= sy_ram(to_integer(sy_rp));
            sy_f <= sy_q;
        end if;
    end process p_sync;

    ---------------------------------------------------------------------------
    -- [D] DISPLAY CELL ENGINE.  e_c counts clocks from g_start: pixel x is at stage K when e_c = x + K.  Window w =
    -- clocks 8w .. 8w + 7 (slot = e_c mod 8).  Cell s + 1 of the line above (A) and of the line above that (B) is
    -- read at slot 4 of window s and enters the sliding window at slot 6 (cell 0 at clock 1, as its own left
    -- neighbour).  Cell j: slopes and height above sea at slot 3 of window j + 1, magnitudes 4, |grad| 5.  The
    -- serial multiplier takes one 8-bit digit a clock (operands at the issue slot, product 1 clock later, the
    -- accumulator 2 clocks later; a high digit shift-adds the accumulator >> 7):
    --   issue 4, 5        kf = (A - sea) N16 >> 8     acc 6 load, 7 shift-add       -> kf at slot 0 (window j + 2)
    --         6           g = |grad| NG7 >> 4         acc 0 load                    -> g at 1
    --         7, 0, 1, 2  t = (dx CX + dy CY) >> 8    acc 1 load, 2 add, 3 sh-add, 4 add -> t at 5
    --         3           gw = g w' >> 11             acc 5 load                    -> gw at 6
    -- The lerps load cell j at slot 6 of window j + 2 (e_c = 8j + 22): pixels 8j .. 8j + 7 (stage 23) run from
    -- cell j - 1 to cell j; the segment's line widths switch at slot 0 of window j + 3 (pixel 8j at stage 25).
    ---------------------------------------------------------------------------
    p_dcell : process(clk)
        variable v_sl  : unsigned(2 downto 0);
        variable v_a, v_b : unsigned(15 downto 0);
        variable v_d, v_k : signed(17 downto 0);
        variable v_ab  : unsigned(15 downto 0);
        variable v_ay  : unsigned(15 downto 0);
        variable v_mx, v_mn : unsigned(11 downto 0);
        variable v_x3, v_y3 : unsigned(12 downto 0);
        variable v_acc : signed(20 downto 0);
        variable v_kf  : signed(19 downto 0);
        variable v_dep : signed(20 downto 0);
        variable v_cell : unsigned(9 downto 0);
        variable v_t   : signed(19 downto 0);
        variable v_w   : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                e_c <= (others => '0');
            elsif e_c /= 4095 then
                e_c <= e_c + 1;
            end if;
            v_sl := e_c(2 downto 0);
            d_last <= g_wm1(10 downto 3);

            -- per line: display line counter, first-line flags, which line RAM holds the line above, hachure row
            if s_zone = '1' then
                o_line <= (others => '0');
            elsif av(0) = '0' and av(1) = '1' then
                o_line <= o_line + 1;
            end if;
            if g_start = '1' then
                d_sel <= s_lp; d_first <= '1';
                if o_line = 0 then d_l0 <= '1'; else d_l0 <= '0'; end if;
                if o_line < 2 then d_l01 <= '1'; else d_l01 <= '0'; end if;
                if C_SV_AYS(to_integer(s_cls))(0) = '1' then
                    if o_line(2 downto 0) = "000" then d_hrow <= '1'; else d_hrow <= '0'; end if;
                else
                    if o_line(3 downto 0) = "0000" then d_hrow <= '1'; else d_hrow <= '0'; end if;
                end if;
                d_ra <= (others => '0');
            elsif v_sl = 4 then
                v_cell := resize(e_c(11 downto 3), 10) + 1;
                if v_cell > resize(d_last, 10) then d_ra <= d_last; else d_ra <= v_cell(7 downto 0); end if;
            elsif v_sl = 0 then           -- (for the source's tone pole: cell w - 3 of the line above, data at slot 2)
                v_cell := resize(e_c(11 downto 3), 10) - 3;
                if e_c(11 downto 3) < 3 then d_ra <= (others => '0');
                elsif v_cell > resize(d_last, 10) then d_ra <= d_last;
                else d_ra <= v_cell(7 downto 0); end if;
            end if;

            -- the sliding window: cell 0 at clock 1 (also its own left neighbour), cell s + 1 at slot 6 of window s
            if d_l0 = '1' then v_a := unsigned(fl_q);
            elsif d_sel = '1' then v_a := unsigned(tl0_q);
            else v_a := unsigned(tl1_q); end if;
            if d_sel = '1' then v_b := unsigned(tl1_q); else v_b := unsigned(tl0_q); end if;
            if v_sl = 2 then s_av <= v_a; end if;
            if e_c = 1 then
                aw2 <= v_a; aw1 <= v_a; bw2 <= v_b;
            elsif v_sl = 6 then
                aw2 <= v_a; aw1 <= aw2; aw0 <= aw1; bw2 <= v_b; bw1 <= bw2;
            end if;
            -- slot 3: slope across (per px) and down (per line), both halved; height above sea / 4 (the sea may sit
            -- a little below 0 at P12 0 %)
            if v_sl = 3 then
                v_d := signed(resize(aw2, 18)) - signed(resize(aw0, 18));
                q_dx <= v_d(16 downto 5);
                v_d := signed(resize(aw1, 18)) - signed(resize(bw1, 18));
                if d_l01 = '1' then q_dy <= (others => '0');
                elsif v_d > 8191 then q_dy <= to_signed(4095, 13);
                elsif v_d < -8191 then q_dy <= to_signed(-4095, 13);
                else q_dy <= v_d(13 downto 1); end if;
                v_k := signed(resize(aw1, 18)) - c_sea;
                q_kr <= v_k(17 downto 4);
            end if;
            -- slot 4: magnitudes (down per line, halved on interlaced classes = per px), the fall line's sign
            if v_sl = 4 then
                v_ab := unsigned(abs(resize(q_dx, 16)));
                q_ax <= v_ab(11 downto 0);
                v_ab := unsigned(abs(resize(q_dy, 16)));
                v_ay := v_ab;
                if C_SV_AYS(to_integer(s_cls))(0) = '1' then v_ay := '0' & v_ay(15 downto 1); end if;
                if v_ay > 4095 then q_ay <= (others => '1'); else q_ay <= v_ay(11 downto 0); end if;
                q_hs <= q_dx(11) xor q_dy(12);
            end if;
            -- slot 5: |grad| ~ max + min / 2; the fall line's direction in eighths of a half turn (0 across .. 4 down)
            if v_sl = 5 then
                if q_ax > q_ay then v_mx := q_ax; v_mn := q_ay; else v_mx := q_ay; v_mn := q_ax; end if;
                q_m <= resize(v_mx, 13) + resize(shift_right(v_mn, 1), 13);
                v_x3 := resize(shift_right(q_ax, 1), 13); v_y3 := resize(shift_right(q_ay, 1), 13);
                if shift_left(v_y3, 2) < v_x3 then q_hb <= "000";
                elsif shift_left(v_y3, 1) + v_y3 < shift_left(v_x3, 1) then q_hb <= "001";
                elsif shift_left(v_y3, 1) < shift_left(v_x3, 1) + v_x3 then q_hb <= "010";
                elsif v_y3 < shift_left(v_x3, 2) then q_hb <= "011";
                else q_hb <= "100"; end if;
            end if;

            -- the serial multiplier (16 x 7): operands by issue slot (6-bit low digits unsigned, high digits signed)
            case to_integer(v_sl) is
                when 4      => mu_a <= q_kr;                     mu_d <= signed(resize(c_n16(5 downto 0), 7));
                when 5      => mu_a <= q_kr;                     mu_d <= signed(resize(c_n16(9 downto 6), 7));
                when 6      => mu_a <= signed(resize(q_m, 14));  mu_d <= signed(resize(c_ng7(5 downto 0), 7));
                when 7      => mu_a <= resize(q_dx, 14);         mu_d <= signed(resize(unsigned(c_cx(5 downto 0)), 7));
                when 0      => mu_a <= resize(q_dy, 14);                 mu_d <= signed(resize(unsigned(c_cy(5 downto 0)), 7));
                when 1      => mu_a <= resize(q_dx, 14);         mu_d <= resize(c_cx(11 downto 6), 7);
                when 2      => mu_a <= resize(q_dy, 14);                 mu_d <= resize(c_cy(11 downto 6), 7);
                when others => mu_a <= signed(resize(q_g, 14));  mu_d <= signed(resize(unsigned(wl_f(5 downto 0)), 7));
            end case;
            mu_p <= mu_a * mu_d;
            case to_integer(v_sl) is
                when 6 | 0 | 1 | 5 => v_acc := (others => '0');
                when 7 | 3         => v_acc := shift_right(mu_acc, 6);
                when others        => v_acc := mu_acc;
            end case;
            mu_acc <= v_acc + mu_p;

            -- products
            if v_sl = 0 then            -- kf (bands, Q12); the waterline table address = depth x 32 (Tints: x 3/8)
                v_kf := mu_acc(17 downto 0) & "00";
                n_kf <= v_kf;
                if v_kf(19) = '1' then
                    v_dep := not resize(v_kf, 21);
                    if s_wlin = '0' then v_dep := shift_right(v_dep, 2) + shift_right(v_dep, 3); end if;
                    if v_dep(20 downto 15) /= "000000" then wl_a <= (others => '1');
                    else wl_a <= unsigned(v_dep(14 downto 7)); end if;
                else
                    wl_a <= (others => '0');
                end if;
            end if;
            if v_sl = 1 then            -- g: bands (Q12) per virtual px, saturated (|grad| is halved: >> 3)
                if mu_acc(19 downto 15) /= "00000" then q_g <= (others => '1');
                else q_g <= unsigned(mu_acc(14 downto 3)); end if;
            end if;
            if v_sl = 5 then            -- the shade a = t (Q8) within the map's range (its gain is in CX / CY)
                v_t := mu_acc(20 downto 1);
                if v_t < c_al then n_a <= c_al;
                elsif v_t > c_au then n_a <= c_au;
                else n_a <= v_t(10 downto 0); end if;
            end if;
            if v_sl = 6 then            -- gw: waterline index (Q5) per virtual px (w' is Q3)
                n_gw <= unsigned(mu_acc(17 downto 10));
            end if;

            -- hachure store: on a hachure row's first line, even cell j at slot 1 of window j + 2: direction |
            -- weight (land only; |grad| against the field's three thresholds, K2)
            if v_sl = 1 and d_hrow = '1' and e_c(3) = '0' and e_c(11 downto 4) /= 0 then
                hc_we <= '1'; hc_wa <= e_c(11 downto 4);
                if n_kf(19) = '1' or q_m < c_h1 then v_w := "00";
                elsif q_m < c_h2 then v_w := "01";
                elsif q_m < c_h3 then v_w := "10";
                else v_w := "11"; end if;
                if q_hs = '1' and q_hb /= "000" then
                    hc_wd <= "000" & std_logic_vector("000" - q_hb) & std_logic_vector(v_w);
                else
                    hc_wd <= "000" & std_logic_vector(q_hb) & std_logic_vector(v_w);
                end if;
            else
                hc_we <= '0';
            end if;

            -- the lerps load cell j at slot 6 of window j + 2
            if v_sl = 6 and e_c(11 downto 4) /= 0 then
                if d_first = '1' then
                    l_kf <= shift_left(resize(n_kf, 23), 3); l_dk <= (others => '0');
                    l_a <= shift_left(resize(n_a, 14), 3); l_da <= (others => '0');
                    l_w <= shift_left(signed(resize(unsigned(wl_f(15 downto 7)), 13)), 3); l_dw <= (others => '0');
                    d_first <= '0';
                else
                    l_kf <= shift_left(resize(c_kf, 23), 3); l_dk <= resize(n_kf, 21) - resize(c_kf, 21);
                    l_a <= shift_left(resize(c_a, 14), 3); l_da <= resize(n_a, 12) - resize(c_a, 12);
                    l_w <= shift_left(signed(resize(c_w, 13)), 3);
                    l_dw <= signed(resize(unsigned(wl_f(15 downto 7)), 10)) - signed(resize(c_w, 10));
                end if;
                c_kf <= n_kf; c_a <= n_a; c_w <= unsigned(wl_f(15 downto 7));
            else
                l_kf <= l_kf + resize(l_dk, 23);
                l_a <= l_a + resize(l_da, 14);
                l_w <= l_w + resize(l_dw, 13);
            end if;
            -- cell j's widths at slot 7 of window j + 2: stage 25 sees them for pixels 8j .. 8j + 7 (as the lerps)
            if v_sl = 7 then
                s_g <= q_g; s_gw <= n_gw;
                s_g3 <= resize(q_g, 13) + resize(shift_right(q_g, 1), 13);
            end if;
        end if;
    end process p_dcell;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH (generated timing; pK_ = the pixel whose avid is av(K))
    --   23 lerps   24 band position, distance to the nearest band, foam, waterline phase, tint table address, shade
    --   25 contour / waterline coverage, tint step (table)   26 palette address   27 EBR   28 fabric; overlay
    --   priority (border > coast > contour > hachure > graticule > waterline > foam), shade amount
    --   29 shade operands (chroma U on even pixels, V on odd), overlay colour address   30 products
    --   31 shaded tint, chroma hold   32 blend average; chroma (overlay at half cover or more), gated   33 blend
    --   34 black floor   35 compose
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_kf  : signed(19 downto 0);
        variable v_w   : unsigned(8 downto 0);
        variable v_wr  : unsigned(8 downto 0);
        variable v_it  : signed(7 downto 0);
        variable v_si  : unsigned(7 downto 0);
        variable v_a   : signed(10 downto 0);
        variable v_g   : unsigned(13 downto 0);
        variable v_tf, v_th : unsigned(13 downto 0);
        variable v_b5  : std_logic;
        variable v_full, v_half : std_logic;
        variable v_cl  : unsigned(2 downto 0);
        variable v_gw  : unsigned(7 downto 0);
        variable v_wf, v_wh : unsigned(7 downto 0);
        variable v_mp  : unsigned(1 downto 0);
        variable v_ok, v_oa : unsigned(2 downto 0);
        variable v_al  : signed(11 downto 0);
        variable v_y   : signed(11 downto 0);
        variable v_c   : signed(11 downto 0);
        variable v_ov  : unsigned(9 downto 0);
        variable v_s   : unsigned(10 downto 0);
        variable v_by  : signed(10 downto 0);
        variable v_n   : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            ------------------------------------------------------------------ 24
            v_kf := l_kf(22 downto 3);
            if v_kf(11) = '1' then p24_d <= resize(unsigned(not v_kf(10 downto 0)), 12);
            else p24_d <= resize(unsigned(v_kf(10 downto 0)), 12); end if;
            if v_kf(11) = '1' then p24_kn <= v_kf(19 downto 12) + 1; else p24_kn <= v_kf(19 downto 12); end if;
            p24_land <= not v_kf(19);
            if v_kf(19) = '1' and v_kf >= -307 then p24_fm <= "11";
            elsif v_kf(19) = '1' and v_kf >= -614 then p24_fm <= "10";
            elsif v_kf(19) = '1' and v_kf >= -1024 then p24_fm <= "01";
            else p24_fm <= "00"; end if;
            -- waterline index relative to the surf phase: distance to the nearest line (Q5), its number
            v_w := unsigned(l_w(11 downto 3));
            v_wr := v_w - resize(c_ph(4 downto 0), 9);
            if v_wr(4) = '1' then p24_dw <= to_unsigned(16, 5) - resize(v_wr(3 downto 0), 5);
            else p24_dw <= resize(v_wr(3 downto 0), 5); end if;
            if v_wr(4) = '1' then p24_nw <= resize(v_wr(8 downto 5), 5) + 1;
            else p24_nw <= resize(v_wr(8 downto 5), 5); end if;
            -- tint table address: side & band (land k up, sea -k - 1 down), clamped to 63
            v_it := v_kf(19 downto 12);
            if v_kf(19) = '0' then v_si := unsigned(v_it); else v_si := unsigned(not v_it); end if;
            if v_si > 63 then p24_ta <= v_kf(19) & "111111";
            else p24_ta <= v_kf(19) & v_si(5 downto 0); end if;
            -- shade: land a; sea (Atlas Tints) a/4; otherwise none
            v_a := l_a(13 downto 3);
            if v_kf(19) = '0' then p24_a <= v_a;
            elsif s_map = 0 and s_wlin = '0' then p24_a <= shift_right(v_a, 2);   -- (a/4: no self-add on the sign)
            else p24_a <= (others => '0'); end if;

            ------------------------------------------------------------------ 25
            -- contour coverage (d against the segment's g): core coast < g, bold (every fifth) < 3g/4, thin < g/2;
            -- every shoulder reaches 2g, so a line centred on a row keeps its shoulders (no single-row hard line)
            v_g := resize(s_g, 14);
            v_b5 := f_m5(p24_kn);
            v_th := shift_left(v_g, 1);
            if p24_kn = 0 then
                v_tf := v_g;
            elsif v_b5 = '1' then
                v_tf := resize(shift_right(s_g3, 1), 14);
            else
                v_tf := shift_right(v_g, 1);
            end if;
            if resize(p24_d, 14) < v_tf then v_full := '1'; else v_full := '0'; end if;
            if resize(p24_d, 14) < v_th then v_half := '1'; else v_half := '0'; end if;
            if p24_kn = 0 then
                if v_full = '1' then v_cl := "100"; elsif v_half = '1' then v_cl := "011"; else v_cl := "000"; end if;
                p25_ck <= "010";
            else
                if v_b5 = '1' then
                    if v_full = '1' then v_cl := "011"; elsif v_half = '1' then v_cl := "010"; else v_cl := "000"; end if;
                else
                    if v_full = '1' then v_cl := "010"; elsif v_half = '1' then v_cl := "001"; else v_cl := "000"; end if;
                end if;
                if p24_kn < 0 then p25_ck <= "001"; else p25_ck <= "000"; end if;
                -- Waterlines: no sea contours; Hachures: only the coast
                if (p24_kn < 0 and s_wlin = '1') or s_hach = '1' then v_cl := "000"; end if;
            end if;
            p25_cl <= v_cl;
            -- waterlines (Waterlines: lines 1 .. 9, 3/8 and 7/8 of gw) / surf (Tints: 1 .. 2, 1/2 and 1 of gw)
            v_gw := s_gw;
            if s_wlin = '1' then
                v_wf := shift_right(v_gw, 2) + shift_right(v_gw, 3); v_wh := v_gw - shift_right(v_gw, 3);
            else
                v_wf := shift_right(v_gw, 1); v_wh := v_gw;
            end if;
            v_cl := "000";
            if p24_land = '0' and p24_nw /= 0 and ((s_wlin = '1' and p24_nw <= 9) or (s_wlin = '0' and p24_nw <= 2)) then
                if resize(p24_dw, 8) < v_wf then
                    if s_wlin = '0' then
                        if p24_nw = 1 then v_cl := "010"; else v_cl := "001"; end if;
                    elsif p24_nw <= 5 then v_cl := "011"; else v_cl := "010"; end if;
                elsif resize(p24_dw, 8) < v_wh then
                    if s_wlin = '1' and p24_nw <= 5 then v_cl := "010"; else v_cl := "001"; end if;
                end if;
            end if;
            p25_wl <= v_cl;
            if s_wlin = '0' then p25_fm <= p24_fm; else p25_fm <= "00"; end if;
            p25_land <= p24_land;
            p25_a <= p24_a;

            ------------------------------------------------------------------ 26 palette address (EBR 27, fabric 28)
            if p25_land = '0' and s_wlin = '1' and s_map /= 3 then v_mp := "10"; else v_mp := s_map; end if;
            pal_a <= v_mp & (not p25_land) & unsigned(tt_q(4 downto 0));
            pcl(26) <= p25_cl; pwl(26) <= p25_wl; pck(26) <= p25_ck; pfm(26) <= p25_fm;
            pcl(27) <= pcl(26); pwl(27) <= pwl(26); pck(27) <= pck(26); pfm(27) <= pfm(26);
            pland(26) <= p25_land; pland(27) <= pland(26);
            p26_a <= p25_a; p27_a <= p26_a;
            ------------------------------------------------------------------ 28 overlay priority, shade amount
            v_ok := "000"; v_oa := "000";
            if pfm(27) /= "00" then v_ok := "011"; v_oa := '0' & pfm(27); end if;          -- foam
            if pwl(27) /= "000" then                                                       -- waterline / surf
                if s_wlin = '1' then v_ok := "001"; else v_ok := "011"; end if;
                v_oa := pwl(27);
            end if;
            if p27_gl /= "00" and s_nogr = '0' then v_ok := "100"; v_oa := '0' & p27_gl; end if;   -- graticule
            if p27_hb = '1' and s_hach = '1' and pland(27) = '1' then v_ok := "101"; v_oa := "100"; end if;
            if pcl(27) /= "000" then v_ok := pck(27); v_oa := pcl(27); end if;             -- contours / coast
            if p27_bd /= "00" and s_nogr = '0' then                                        -- border
                if p27_bd = "01" then v_ok := "110"; else v_ok := "111"; end if;
                v_oa := "100";
            end if;
            p28_ok <= v_ok; p28_oa <= v_oa;
            -- shade amount al (Q8, <= 0.55): toward black (a < 0: -a) or toward white (a <= AU)
            if p27_a < 0 then
                v_al := -resize(p27_a, 12);
                if v_al > 141 then v_al := to_signed(141, 12); end if;
                p28_dk <= '1';
            else
                v_al := resize(p27_a, 12);
                p28_dk <= '0';
            end if;
            p28_al <= unsigned(v_al(7 downto 0));
            ------------------------------------------------------------------ 29 (pal_f: pixel 28's tint)
            p29_y <= unsigned(pal_f(29 downto 20));
            if p28_dk = '1' then v_by := to_signed(64, 11) - signed(resize(unsigned(pal_f(29 downto 20)), 11));
            else v_by := to_signed(940, 11) - signed(resize(unsigned(pal_f(29 downto 20)), 11)); end if;
            p29_by <= v_by(10 downto 2);
            if e_c(0) = '0' then
                p29_c <= signed(resize(unsigned(pal_f(19 downto 10)), 11)) - 512; p29_ph <= '0';
            else
                p29_c <= signed(resize(unsigned(pal_f(9 downto 0)), 11)) - 512; p29_ph <= '1';
            end if;
            p29_ay <= p28_al(7 downto 2);
            v_n := resize(p28_al, 9) + 32;              -- chroma kept: 1, 3/4, 1/2 (al rounded to quarters)
            p29_n <= v_n(7 downto 6);
            ovc_a <= e_c(2 downto 0) & s_map & p28_ok;  -- (the 32 colours repeat 8 times: the ROM fills an EBR)
            poa(29) <= p28_oa;
            for k in 30 to 32 loop poa(k) <= poa(k - 1); end loop;
            ------------------------------------------------------------------ 30
            p30_py <= p29_by * signed(resize(p29_ay, 7));
            case to_integer(p29_n) is
                when 0      => p30_cs <= (others => '0');
                when 1      => p30_cs <= shift_right(p29_c, 2);
                when others => p30_cs <= shift_right(p29_c, 1);
            end case;
            p30_y <= p29_y; p30_c <= p29_c; p30_ph <= p29_ph;
            ------------------------------------------------------------------ 31 shaded tint; chroma 4:2:2 hold
            v_y := signed(resize(p30_y, 12)) + resize(shift_right(p30_py, 4), 12);
            p31_y <= unsigned(v_y(9 downto 0));
            v_c := resize(p30_c, 12) - resize(p30_cs, 12) + 512;     -- (256 .. 1023: no clamp)
            if av(30) = '0' then          -- (a blank pixel resets the hold: the line's first V is neutral)
                hu <= to_unsigned(512, 10); hv <= to_unsigned(512, 10);
            elsif p30_ph = '0' then hu <= unsigned(v_c(9 downto 0)); else hv <= unsigned(v_c(9 downto 0)); end if;
            ------------------------------------------------------------------ 32 (ovc_f: pixel 31's overlay colour)
            v_ov := unsigned(ovc_f(15 downto 10)) & "0000";
            p32_oy <= v_ov; p32_y <= p31_y;
            v_s := resize(p31_y, 11) + v_ov; p32_my <= v_s(10 downto 1);
            if av(31) = '0' then
                p32_u <= to_unsigned(512, 10); p32_v <= to_unsigned(512, 10);
            elsif poa(31)(2) = '1' or poa(31)(1) = '1' then
                p32_u <= unsigned(ovc_f(9 downto 5)) & "00000"; p32_v <= unsigned(ovc_f(4 downto 0)) & "00000";
            else
                p32_u <= hu; p32_v <= hv;
            end if;
            ------------------------------------------------------------------ 33 luma blend: 0, 1/4, 1/2, 3/4, 1
            if poa(32) = 1 then v_s := resize(p32_my, 11) + p32_y; else v_s := resize(p32_my, 11) + p32_oy; end if;
            case to_integer(poa(32)) is
                when 0      => p33_y <= p32_y;
                when 1 | 3  => p33_y <= v_s(10 downto 1);
                when 2      => p33_y <= p32_my;
                when others => p33_y <= p32_oy;
            end case;
            ------------------------------------------------------------------ 34 black floor, 35 compose
            if p33_y < 64 then p34_y <= to_unsigned(64, 10); else p34_y <= p33_y; end if;
            if av(C_LAT - 6) = '0' then c_y <= to_unsigned(64, 10); else c_y <= p34_y; end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [P] GRATICULE: straight parallels and meridians (the prototype's curvature is cut: spec cut order 3), 175
    -- virtual px a step.  BORDER: paper margin, neatlines and a piano-key scale (half a graticule step, keyed by the graticule
    -- phase along the nearer edge) by per-mode real-line thresholds.  HACHURES: 16 x 16 px cells (interlaced
    -- 16 x 8 lines), direction | weight from the cell store, one stroke each from the stroke ROM.
    ---------------------------------------------------------------------------
    p_grid : process(clk)
        variable v_z   : unsigned(2 downto 0);
        variable v_xl, v_xr : unsigned(5 downto 0);
        variable v_xe  : unsigned(5 downto 0);
        variable v_d10 : unsigned(9 downto 0);
        variable v_gl  : unsigned(1 downto 0);
        variable v_k   : std_logic;
        variable v_yy, v_xx : unsigned(3 downto 0);
        variable v_ye  : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- per line (g_start): the parallels' base phase, the distance to the top / bottom edge
            if s_zone = '1' then
                gr_yb <= C_SV_GYB0(to_integer(s_cls));
            elsif g_start = '1' then
                gr_yb <= gr_yb + C_SV_GDY(to_integer(s_cls));
            end if;
            if g_start = '1' then
                if o_line < s_h - 1 - o_line then v_ye := o_line; else v_ye := s_h - 1 - o_line; end if;
                if v_ye > 63 then bd_ye <= (others => '1'); else bd_ye <= v_ye(5 downto 0); end if;
            end if;
            -- per pixel, pixel 0 at stage 24
            if e_c = 23 then
                gr_x <= C_SV_GX00(to_integer(s_cls));
                bd_x <= (others => '0'); bd_xr <= g_wm1;
            else
                gr_x <= gr_x + C_SV_GDX(to_integer(s_cls));
                bd_x <= bd_x + 1; bd_xr <= bd_xr - 1;
            end if;
            -- 25: the meridian phase; the distance to the nearer edge (6 bits) and whether it is a side edge
            gr_xp <= gr_x;
            -- each side's distance saturated to 6 bits first (zero tests, no 12-bit compare), then the nearer
            -- (interlaced classes: a field line is about two px, so the side distance counts px pairs)
            if C_SV_AYS(to_integer(s_cls))(0) = '1' then
                if bd_x(11 downto 7) = "00000" then v_xl := bd_x(6 downto 1); else v_xl := (others => '1'); end if;
                if bd_xr(11 downto 7) = "00000" then v_xr := bd_xr(6 downto 1); else v_xr := (others => '1'); end if;
            else
                if bd_x(11 downto 6) = "000000" then v_xl := bd_x(5 downto 0); else v_xl := (others => '1'); end if;
                if bd_xr(11 downto 6) = "000000" then v_xr := bd_xr(5 downto 0); else v_xr := (others => '1'); end if;
            end if;
            if v_xl < v_xr then v_xe := v_xl; else v_xe := v_xr; end if;
            if v_xe < bd_ye then p25_e <= v_xe; p25_sd <= '1'; else p25_e <= bd_ye; p25_sd <= '0'; end if;
            -- 26: graticule coverage (full / half) on the folded phases, border zone and keys
            v_gl := "00";
            if gr_yb(15) = '1' then v_d10 := not gr_yb(15 downto 6); else v_d10 := gr_yb(15 downto 6); end if;
            if v_d10 < C_SV_GTFY(to_integer(s_cls)) then v_gl := "10";
            elsif v_d10 < C_SV_GTHY(to_integer(s_cls)) then v_gl := "01"; end if;
            if gr_xp(15) = '1' then v_d10 := not gr_xp(15 downto 6); else v_d10 := gr_xp(15 downto 6); end if;
            if v_d10 < C_SV_GTFX(to_integer(s_cls)) then v_gl := "10";
            elsif v_d10 < C_SV_GTHX(to_integer(s_cls)) and v_gl = "00" then v_gl := "01"; end if;
            p26_gl <= v_gl;
            if p25_e < C_SV_B1Y(to_integer(s_cls)) then v_z := "000";
            elsif p25_e < C_SV_B2Y(to_integer(s_cls)) then v_z := "001";
            elsif p25_e < C_SV_B3Y(to_integer(s_cls)) then v_z := "010";
            elsif p25_e < C_SV_B4Y(to_integer(s_cls)) then v_z := "011";
            elsif p25_e < C_SV_B5Y(to_integer(s_cls)) then v_z := "100";
            else v_z := "101"; end if;
            if p25_sd = '1' then v_k := gr_yb(15); else v_k := gr_xp(15); end if;
            case to_integer(v_z) is
                when 1 | 3 => p26_bd <= "10";
                when 2 =>
                    if v_k = '0' then p26_bd <= "10"; else p26_bd <= "01"; end if;
                when 0 | 4 => p26_bd <= "01";
                when others => p26_bd <= "00";
            end case;
            p27_gl <= p26_gl; p27_bd <= p26_bd;

            -- hachures: hx = x + 12 for the pixel at stage 20 (cell (x - 4) / 16 + 1 = the store address, written at
            -- slot 1 of window 2j + 2 for cells 2j, 2j + 1); cell store address at 21 (data 23), stroke ROM address
            -- at 24 (data 26), the stroke bit at 27
            if g_start = '1' then
                hx <= to_unsigned(4096 - 8, 12);
                if C_SV_AYS(to_integer(s_cls))(0) = '1' then hy <= o_line(2 downto 0) & '0';
                else hy <= o_line(3 downto 0); end if;
            else
                hx <= hx + 1;
            end if;
            hc_ra <= hx(11 downto 4);
            phx(21) <= hx(3 downto 0); phx(22) <= phx(21); phx(23) <= phx(22);
            -- point symmetric strokes: rows 8 .. 15 read row 15 - y, column 15 - x
            if hy(3) = '1' then v_yy := not hy; v_xx := not phx(23);
            else v_yy := hy; v_xx := phx(23); end if;
            ha_a <= unsigned(hc_f(4 downto 2)) & unsigned(hc_f(1 downto 0)) & v_yy(2 downto 0) & v_xx(3 downto 1);
            px0(24) <= v_xx(0); px0(25) <= px0(24); px0(26) <= px0(25);
            if px0(26) = '1' then p27_hb <= ha_f(1); else p27_hb <= ha_f(0); end if;
        end if;
    end process p_grid;

    ---------------------------------------------------------------------------
    -- [F] Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent 8-sums, resynced to neutral once
    -- 8 blank samples are in), luma [1 2 1]/4 at the same centre, luma 13/16, the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- chroma enters at stage 32, luma at 35: both leave at stage 40 (C_LAT)
            s_bah <= s_bah(6 downto 0) & av(32);
            yd(1) <= c_y; yd(2) <= yd(1);
            if s_bah = "00000000" and av(32) = '0' then     -- (the line's first sample is summed, not skipped)
                s_bau <= to_unsigned(1024, 11); s_bav <= to_unsigned(1024, 11);
            else
                s_bau <= s_bau + p32_u(9 downto 2) - unsigned(s_fa(15 downto 8));
                s_bav <= s_bav + p32_v(9 downto 2) - unsigned(s_fa(7 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_s := resize(c_y, 12) + shift_left(resize(yd(1), 12), 1) + resize(yd(2), 12);
            o_y1 <= v_s(11 downto 2);
            v_s := resize(s_bau, 12) + s_baud; o_u2 <= v_s(11 downto 2);
            v_s := resize(s_bav, 12) + s_bavd; o_v2 <= v_s(11 downto 2);
            if o_y1 > 64 then v_dl := o_y1 - 64; else v_dl := (others => '0'); end if;
            o_y2 <= o_y1 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            o_y3 <= o_y2; o_u3 <= o_u2; o_v3 <= o_v2;
            if av(C_LAT - 1) = '1' then
                o_y4 <= o_y3; o_u4 <= o_u3; o_v4 <= o_v3;
            else
                o_y4 <= to_unsigned(64, 10); o_u4 <= to_unsigned(512, 10); o_v4 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(o_y4);
    data_out.u       <= std_logic_vector(o_u4);
    data_out.v       <= std_logic_vector(o_v4);
    data_out.hsync_n <= sy_f(0);
    data_out.vsync_n <= sy_f(1);
    data_out.field_n <= sy_f(2);
    data_out.avid    <= av(C_LAT);

end architecture survey;
