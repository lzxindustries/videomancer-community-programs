-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Kirlian v0.1.0 -- Patchbay: the camera on a Kirlian plate
--
-- The camera is a key over the whole frame: its luma through an 8-px cell box, a one-pole down the screen and a
-- ramp along the line, auto-ranged per field; the dark parts are the object on the plate, the light parts the plate
-- (a wider pole joins light specks to the object: the size filter).  With no picture, K6 at 0 or S11 Osc, a
-- drifting three-sine oscillator stands in.  A coarse map of the key (32-px cells at HD, 16 at SD) gets a two-pass
-- chamfer distance transform in each vertical blank, in units of the streamers' reach; bilinearly interpolated it
-- is the distance u from the outline, its slope the field direction (eight orientations) and the field strength
-- (low on the ridge between two parts: the dark gap).  Per orientation a stripe coordinate (two small products)
-- counts across the field lines; each stripe is one streamer whose hash deals its reach, brightness, wander phase,
-- fork and tip spark, re-dealt by the crackle clock.  A finer stripe set is the root fur.  Horizontal arcs jump the
-- gaps above 65 % voltage.  Colourizer on the distance, white-hot root line at the key's threshold crossing, glow
-- from the distance.  Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4, blanking gate.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.kirlian_pkg.all;
use work.all;

architecture kirlian of program_top is
    constant C_F   : integer := 24;   -- colour out (s_yF)
    constant C_AVO : integer := 32;   -- output avid, level with the output filters' centre
    constant C_SYL : integer := 36;   -- sync latency = processing_delay_clks
    attribute no_rw_check : boolean;

    function f_sb(v : unsigned(3 downto 0)) return unsigned is
        type t_s is array (0 to 15) of integer;
        constant C_SB : t_s := (12, 5, 6, 11, 9, 0, 10, 13, 3, 14, 15, 8, 4, 7, 1, 2);
    begin
        return to_unsigned(C_SB(to_integer(v)), 4);
    end function;
    -- 12-bit hash: add-rotate, two S-box rounds with a bit permutation
    function f_h12(v : unsigned(11 downto 0)) return unsigned is
        variable s, p : unsigned(11 downto 0);
    begin
        s := v + (v(4 downto 0) & v(11 downto 5));
        s := f_sb(s(11 downto 8)) & f_sb(s(7 downto 4)) & f_sb(s(3 downto 0));
        p := s(4) & s(0) & s(9) & s(5) & s(1) & s(10) & s(6) & s(2) & s(11) & s(7) & s(3) & s(8);
        p := p xor x"C69";
        return f_sb(p(11 downto 8)) & f_sb(p(7 downto 4)) & f_sb(p(3 downto 0));
    end function;
    function f_sat8(v : unsigned) return unsigned is
    begin
        if v > 255 then return to_unsigned(255, 8); else return resize(v, 8); end if;
    end function;
    function f_abs7(v : signed(7 downto 0)) return unsigned is   -- |v| (one's complement), 7 bits
    begin
        if v(7) = '1' then return unsigned(not v(6 downto 0)); else return unsigned(v(6 downto 0)); end if;
    end function;
    function f_add8(a, w : unsigned(7 downto 0)) return unsigned is   -- saturating add
        variable s : unsigned(8 downto 0);
    begin
        s := resize(a, 9) + w;
        if s(8) = '1' then return to_unsigned(255, 8); else return s(7 downto 0); end if;
    end function;
    function f_min8(a, b : unsigned(7 downto 0)) return unsigned is
    begin
        if a < b then return a; else return b; end if;
    end function;
    ---------------------------------------------------------------------------
    -- [A] shell: timing / zone / width, generated avid, sync ring
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';
    type t_syr is array (0 to 63) of std_logic_vector(3 downto 0);
    signal syr : t_syr := (others => "1111");
    attribute no_rw_check of syr : signal is true;
    signal sy_wp : unsigned(5 downto 0) := to_unsigned(C_SYL - 2, 6);
    signal sy_rp : unsigned(5 downto 0) := (others => '0');
    signal sy_q, sy_f : std_logic_vector(3 downto 0) := "1111";
    signal av : std_logic_vector(0 to C_AVO) := (others => '0');

    -- raster class (field latched): cell shifts, virtual scale, interlace
    signal c_csh  : std_logic := '1';                            -- cell width: 1 = 32 px, 0 = 16 px
    signal c_csv  : unsigned(2 downto 0) := to_unsigned(5, 3);   -- cell height 2^csv field lines (3 .. 5)
    signal c_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);   -- 2 x virtual px per px (2 1080, 3 720, 4 SD)
    signal c_il   : std_logic := '0';                            -- interlaced: two frame lines a field line
    signal c_cvn  : unsigned(13 downto 0) := to_unsigned(6400, 14);  -- virtual cell size x 200
    signal c_sb   : unsigned(6 downto 0) := to_unsigned(64, 7);  -- arc row pitch (field lines)
    signal c_nc   : unsigned(5 downto 0) := to_unsigned(60, 6);
    signal c_nr   : unsigned(5 downto 0) := to_unsigned(33, 6);
    signal c_ncw, c_nm1 : unsigned(10 downto 0) := to_unsigned(60, 11);
    signal s_lcnt : unsigned(10 downto 0) := (others => '0');

    -- [B] switches and knobs (field latched / glided)
    signal s_s7, s_s8, s_s9, s_s10, s_src : std_logic := '0';
    signal c_col  : unsigned(1 downto 0) := "00";
    signal s_k4   : unsigned(9 downto 0) := (others => '0');
    signal k_1, k_2, k_3, k_5, k_p : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal g_gi, g_gd : unsigned(2 downto 0) := (others => '0');
    signal g_tg, g_cu, g_nw : unsigned(9 downto 0) := (others => '0');
    signal k_6e   : unsigned(9 downto 0) := (others => '0');   -- camera strength in use (presence-gated)
    signal s_pcnt : unsigned(12 downto 0) := (others => '0');
    signal s_pres : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [S] source: camera luma, or the oscillator; K6 mix
    signal o_px, o_pd, o_ly, o_ld : unsigned(11 downto 0) := (others => '0');
    signal o_t1, o_t2, o_t3 : unsigned(11 downto 0) := (others => '0');
    signal o_fx, o_fy, o_fd : unsigned(4 downto 0) := (others => '0');
    signal o_s1, o_s2, o_s3 : unsigned(6 downto 0) := (others => '0');
    signal o_l  : unsigned(7 downto 0) := (others => '0');
    signal s_y8 : unsigned(7 downto 0) := (others => '0');
    signal s_md : signed(8 downto 0) := (others => '0');
    signal s_mk : unsigned(3 downto 0) := (others => '0');
    signal s_ml, s_ol, s_ol2 : unsigned(7 downto 0) := (others => '0');
    signal s_mp : signed(12 downto 0) := (others => '0');
    signal s_ml1, s_ml2 : unsigned(7 downto 0) := (others => '0');
    signal s_ls : unsigned(7 downto 0) := (others => '0');

    -- [L] the key: 8-px cell box, two vertical poles (fine 1/4, wide 1/16) in one block RAM, ramp / pole along the line
    type t_pr is array (0 to 255) of std_logic_vector(23 downto 0);
    signal pr : t_pr := (others => (others => '0'));
    attribute no_rw_check of pr : signal is true;
    signal pr_rd, pr_f : std_logic_vector(23 downto 0) := (others => '0');
    signal pr_wd : std_logic_vector(23 downto 0) := (others => '0');
    signal pr_we : std_logic := '0';
    signal pr_wa, pr_ra : unsigned(7 downto 0) := (others => '0');
    signal l_sum : unsigned(10 downto 0) := (others => '0');
    signal l_mn  : unsigned(7 downto 0) := (others => '0');
    signal l_fc : std_logic := '1';
    signal l_c1, l_c2, l_ed, l_ed2 : std_logic := '0';
    signal l_rr, l_rm : unsigned(8 downto 0) := (others => '0');
    signal l_top : std_logic := '1';
    signal l_lc  : unsigned(7 downto 0) := (others => '0');
    signal l_lw  : unsigned(7 downto 0) := (others => '0');
    signal l_acc : unsigned(10 downto 0) := (others => '0');
    signal l_st  : signed(8 downto 0) := (others => '0');
    signal l_wh  : unsigned(11 downto 0) := (others => '0');
    signal l_l, l_w : unsigned(7 downto 0) := (others => '0');
    signal l_lo, l_hi : unsigned(7 downto 0) := (others => '0');
    signal c_t, c_t2, c_tw : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal c_rs : unsigned(2 downto 0) := (others => '0');
    signal k_obj : std_logic_vector(7 to 17) := (others => '0');
    signal k_rb, k_gb : unsigned(7 downto 0) := (others => '0');
    signal k_rbs, k_gbs : unsigned(11 downto 0) := (others => '0');
    type t_u4d is array (natural range <>) of unsigned(3 downto 0);
    signal k_root : t_u4d(9 to 17) := (others => (others => '0'));
    signal k_glas : t_u4d(9 to 17) := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- [M] pixel counters; the stage-7 line end
    signal x0 : unsigned(11 downto 0) := (others => '0');
    type t_x is array (1 to 7) of unsigned(11 downto 0);
    signal xd : t_x := (others => (others => '0'));
    signal s_eol : std_logic := '0';                             -- av(7) fell
    -- coverage accumulation (column store + coverage map)
    type t_ca is array (0 to 63) of unsigned(11 downto 0);
    signal ca : t_ca := (others => (others => '0'));
    attribute no_rw_check of ca : signal is true;
    signal ca_rd, ca_f, ca_wd : unsigned(11 downto 0) := (others => '0');
    signal ca_we : std_logic := '0';
    signal ca_wa, ca_ra : unsigned(5 downto 0) := (others => '0');
    signal a_seg : unsigned(5 downto 0) := (others => '0');
    signal a_k : unsigned(5 downto 0) := (others => '0');
    signal a_fy : unsigned(4 downto 0) := (others => '0');
    signal a_rb : unsigned(10 downto 0) := (others => '0');
    type t_cv is array (0 to 2047) of unsigned(3 downto 0);
    signal cv : t_cv := (others => (others => '0'));
    attribute no_rw_check of cv : signal is true;
    signal cv_we : std_logic := '0';
    signal cv_wa, cv_ra : unsigned(10 downto 0) := (others => '0');
    signal cv_wd : unsigned(3 downto 0) := (others => '0');
    signal cv_rd, cv_f : unsigned(3 downto 0) := (others => '0');
    -- the distance map (written in the vertical blank, read by the display)
    type t_dm is array (0 to 2047) of unsigned(7 downto 0);
    signal dm : t_dm := (others => (others => '1'));
    attribute no_rw_check of dm : signal is true;
    signal dm_we : std_logic := '0';
    signal dm_wa : unsigned(10 downto 0) := (others => '0');
    signal dm_wd : unsigned(7 downto 0) := (others => '1');
    signal dm_rd, dm_f : unsigned(7 downto 0) := (others => '1');

    -- [V] vblank: per-field constants, then the chamfer passes
    signal f_st  : unsigned(3 downto 0) := (others => '0');
    signal f_mb  : unsigned(9 downto 0) := (others => '0');
    signal f_mp  : unsigned(19 downto 0) := (others => '0');
    signal f_mc  : unsigned(3 downto 0) := (others => '0');
    signal f_busy : std_logic := '0';
    signal f_ix  : unsigned(8 downto 0) := (others => '0');
    signal f_ipq, f_ipf : unsigned(19 downto 0) := (others => '0');
    signal f_ms  : unsigned(19 downto 0) := (others => '0');
    signal f_dn  : unsigned(13 downto 0) := (others => '0');
    signal f_dq  : unsigned(13 downto 0) := (others => '0');
    signal f_dr  : unsigned(10 downto 0) := (others => '0');
    signal f_lfo : unsigned(15 downto 0) := (others => '0');
    signal f_v   : unsigned(9 downto 0) := (others => '0');
    signal f_r1  : unsigned(9 downto 0) := (others => '0');
    signal f_vf  : unsigned(9 downto 0) := (others => '0');
    signal f_rch : unsigned(9 downto 0) := to_unsigned(120, 10);
    signal f_ep  : unsigned(15 downto 0) := (others => '0');
    signal f_cr  : unsigned(15 downto 0) := (others => '0');
    signal f_cm  : unsigned(8 downto 0) := (others => '0');      -- |K5 - 512| beyond the deadband
    signal c_a, c_b : unsigned(7 downto 0) := to_unsigned(32, 8);
    signal c_ip  : unsigned(15 downto 0) := to_unsigned(5461, 16);   -- stripes per px, Q16
    signal c_w1, c_w2 : unsigned(5 downto 0) := to_unsigned(4, 6);
    signal c_ep  : unsigned(5 downto 0) := (others => '0');
    signal c_crw : unsigned(15 downto 0) := (others => '0');
    signal c_cc  : unsigned(2 downto 0) := (others => '0');      -- crackle membership (0 = none)
    signal c_amp : unsigned(1 downto 0) := "01";                  -- wander amplitude (K2)
    signal c_fk  : unsigned(2 downto 0) := "011";                 -- fork threshold (K2)
    signal c_fs  : unsigned(1 downto 0) := "01";                  -- fork spread
    signal c_f1, c_f2 : unsigned(8 downto 0) := (others => '0');  -- field strength thresholds (|g| / 16)
    signal c_arc : unsigned(3 downto 0) := (others => '0');       -- arc level (voltage above 65 %)
    signal c_gw  : unsigned(1 downto 0) := "10";                  -- glow weight (voltage)
    signal c_dn  : std_logic := '0';                              -- constants done: the chamfer may run
    -- chamfer walk
    signal h_st  : unsigned(2 downto 0) := (others => '0');       -- 0 idle 1 forward 2 drain 3 backward 4 drain
    signal h_go  : std_logic := '0';
    signal h_j, h_k : unsigned(5 downto 0) := (others => '0');
    signal h_ld, h_p : std_logic := '0';
    signal h_ptr, h_wp : unsigned(10 downto 0) := (others => '0');
    signal h_dc  : unsigned(3 downto 0) := (others => '0');
    signal h_done : std_logic := '0';
    signal h_ra  : unsigned(10 downto 0) := (others => '0');
    signal t_v, t_l, t_n, t_b : std_logic_vector(1 to 7) := (others => '0');   -- valid, lead, new-valid, backward
    signal h_q1, h_sd : unsigned(7 downto 0) := (others => '1');
    signal h_w0, h_w1 : unsigned(7 downto 0) := (others => '1');
    signal h_nb, h_base, h_w0b, h_w1a : unsigned(7 downto 0) := (others => '1');
    signal h_p1, h_p2, h_pre, h_s, h_left : unsigned(7 downto 0) := (others => '1');

    -- [D] display interpolation (stage-7 frame)
    signal d_job : unsigned(3 downto 0) := (others => '0');
    signal d_kk  : unsigned(5 downto 0) := (others => '0');
    signal d_pre : std_logic := '0';
    signal d_neg : std_logic := '1';
    signal d_fy  : unsigned(4 downto 0) := (others => '0');
    signal d_j   : unsigned(5 downto 0) := (others => '0');
    signal d_rb0, d_rb1, d_ra : unsigned(10 downto 0) := (others => '0');
    signal d_a, d_b : unsigned(7 downto 0) := (others => '0');
    signal d_df  : signed(8 downto 0) := (others => '0');
    signal d_pr  : signed(14 downto 0) := (others => '0');
    signal d_cc, d_cn : signed(13 downto 0) := (others => '0');   -- column distance, Q5
    signal d_gc, d_gn : signed(8 downto 0) := (others => '0');    -- column vertical slope (per cell)
    signal d_acc : signed(14 downto 0) := (others => '0');
    signal d_stp : signed(14 downto 0) := (others => '0');
    signal d_gac : signed(13 downto 0) := (others => '0');
    signal d_gst : signed(13 downto 0) := (others => '0');
    signal d_gx  : signed(13 downto 0) := (others => '0');
    -- arc rows
    signal b_cnt : unsigned(6 downto 0) := (others => '0');
    signal b_row : unsigned(5 downto 0) := (others => '0');
    signal b_h   : unsigned(7 downto 0) := (others => '0');
    signal b_p1, b_p2 : unsigned(7 downto 0) := (others => '0');
    signal r_z1, r_z2 : unsigned(7 downto 0) := (others => '0');
    signal b_on  : std_logic := '0';

    -- [G] field: u, orientation, strength (stages 8 .. 11)
    type t_u8d is array (natural range <>) of unsigned(7 downto 0);
    signal u_d   : t_u8d(8 to 17) := (others => (others => '0'));
    signal g_gx, g_gy : signed(13 downto 0) := (others => '0');
    signal g_ax, g_ay : unsigned(9 downto 0) := (others => '0');
    signal g_neg : std_logic := '0';
    signal g_k   : unsigned(2 downto 0) := (others => '0');
    signal g_mag : unsigned(10 downto 0) := (others => '0');
    signal g_fg  : t_u4d(11 to 17) := (others => (others => '0'));
    -- arc geometry
    signal r_dy  : signed(7 downto 0) := (others => '0');
    signal r_hit : std_logic_vector(9 to 17) := (others => '0');
    signal r_hal : std_logic_vector(9 to 17) := (others => '0');
    signal r_e   : unsigned(7 downto 0) := (others => '0');

    -- [Q] stripe coordinate
    signal q_xq  : unsigned(27 downto 0) := (others => '0');
    signal q_yq  : unsigned(27 downto 0) := (others => '0');
    type t_s20 is array (8 to 10) of signed(19 downto 0);
    signal q_xd  : t_s20 := (others => (others => '0'));
    signal q_x6, q_x11, q_x15, q_x16, q_y6, q_y11, q_y15, q_y16 : signed(19 downto 0) := (others => '0');
    signal q_px, q_py : signed(19 downto 0) := (others => '0');
    signal q_q   : signed(15 downto 0) := (others => '0');
    signal q_k12, q_k13 : unsigned(2 downto 0) := (others => '0');

    -- [E] the streamer evaluator (stages 14 .. 17) and the fur
    signal e_h, e_hf : unsigned(11 downto 0) := (others => '0');
    signal e_dq, e_dqf : signed(6 downto 0) := (others => '0');
    signal e_dq2 : signed(7 downto 0) := (others => '0');
    signal e_r   : unsigned(7 downto 0) := (others => '0');
    signal e_br, e_tp, e_ev : std_logic := '0';
    signal e_ad, e_ab, e_adf : unsigned(6 downto 0) := (others => '0');
    signal e_gt, e_gtf, e_tip, e_br3 : std_logic := '0';
    signal e_fd  : unsigned(7 downto 0) := (others => '0');
    signal e_i, e_if : unsigned(3 downto 0) := (others => '0');
    signal e_rf  : unsigned(7 downto 0) := (others => '0');
    signal e_wn  : signed(9 downto 0) := (others => '0');
    signal e_sp  : signed(7 downto 0) := (others => '0');
    signal e_fo  : std_logic := '0';

    -- [C] colour
    signal m_lv  : unsigned(3 downto 0) := (others => '0');
    signal c_s1, c_s2, c_s3 : unsigned(4 downto 0) := (others => '0');
    signal c_ob, c_ah, c_al, c_wh : std_logic := '0';
    signal c_u : unsigned(5 downto 0) := (others => '0');
    signal m_ix  : unsigned(5 downto 0) := (others => '0');
    signal m_pal, m_pf : unsigned(23 downto 0) := (others => '0');
    type t_u4l is array (natural range <>) of unsigned(3 downto 0);
    signal m_lvd : t_u4l(19 to 20) := (others => (others => '0'));
    signal m_y   : unsigned(11 downto 0) := (others => '0');
    signal m_cr, m_cb : signed(12 downto 0) := (others => '0');
    signal m_y2, m_u2, m_v2 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal m_gr  : unsigned(15 downto 0) := x"ACE1";
    signal s_yF, s_uF, s_vF : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- [F] output conditioning
    type t_kr is array (0 to 15) of std_logic_vector(15 downto 0);
    signal kr : t_kr := (others => (others => '0'));
    attribute no_rw_check of kr : signal is true;
    signal kr_ra : unsigned(3 downto 0) := (others => '0');
    signal z_w : std_logic_vector(15 downto 0);
    signal z_q, z_f : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal yd : t_u10(1 to 5) := (others => to_unsigned(64, 10));
    type t_cr is array (0 to 15) of std_logic_vector(15 downto 0);
    signal cring : t_cr := (others => x"8080");
    attribute no_rw_check of cring : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_fa : std_logic_vector(15 downto 0) := x"8080";
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal s_y1, s_y2, s_u2, s_v2, s_y3, s_u3, s_v3 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y4 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u4, s_v4 : unsigned(9 downto 0) := to_unsigned(512, 10);

begin
    ---------------------------------------------------------------------------
    -- the sync delay ring (block RAM)
    ---------------------------------------------------------------------------
    p_syr : process(clk)
    begin
        if rising_edge(clk) then
            syr(to_integer(sy_wp)) <= '1' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            sy_q <= syr(to_integer(sy_rp));
            sy_f <= sy_q;
            sy_wp <= sy_wp + 1; sy_rp <= sy_rp + 1;
        end if;
    end process p_syr;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] SWITCHES / KNOBS
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_d : signed(10 downto 0);
        variable v_n : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;

            -- width (max avid run), active lines, camera presence (pixels above ~10 %)
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
                if data_in.y(9 downto 6) /= "0000" and data_in.y(9 downto 5) /= "00010" and s_pcnt(12) = '0' then
                    s_pcnt <= s_pcnt + 1;
                end if;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
                if s_lcnt /= 2047 then s_lcnt <= s_lcnt + 1; end if;
            end if;

            if s_zgo = '1' then
                s_wmax <= (others => '0');
                g_wm1 <= s_wmax - 1;
                s_lcnt <= (others => '0');
                s_pres <= s_pcnt(12);
                s_pcnt <= (others => '0');
                s_s7  <= registers_in(6)(0);
                s_s8  <= registers_in(6)(1);
                s_s9  <= registers_in(6)(2);
                s_s10 <= registers_in(6)(3);
                s_src <= registers_in(6)(4);
                case to_integer(unsigned(s_tid)) is
                    when 0 | 8 =>          -- 480i / 576i: 16-px cells, 8 field lines
                        c_csh <= '0'; c_csv <= "011"; c_xs <= "100"; c_il <= '1'; c_cvn <= to_unsigned(7200, 14);
                        c_sb <= to_unsigned(16, 7);
                    when 4 | 12 =>         -- 480p / 576p
                        c_csh <= '0'; c_csv <= "100"; c_xs <= "100"; c_il <= '0'; c_cvn <= to_unsigned(7200, 14);
                        c_sb <= to_unsigned(32, 7);
                    when 5 | 6 | 14 =>     -- 720p
                        c_csh <= '1'; c_csv <= "101"; c_xs <= "011"; c_il <= '0'; c_cvn <= to_unsigned(9600, 14);
                        c_sb <= to_unsigned(42, 7);
                    when 1 | 2 | 10 =>     -- 1080i
                        c_csh <= '1'; c_csv <= "100"; c_xs <= "010"; c_il <= '1'; c_cvn <= to_unsigned(6400, 14);
                        c_sb <= to_unsigned(32, 7);
                    when others =>         -- 1080p
                        c_csh <= '1'; c_csv <= "101"; c_xs <= "010"; c_il <= '0'; c_cvn <= to_unsigned(6400, 14);
                        c_sb <= to_unsigned(64, 7);
                end case;
                -- grid size from the measured raster (whole cells)
                if c_csh = '1' then v_n := shift_right(s_wmax, 5); else v_n := shift_right(s_wmax, 4); end if;
                if v_n > 63 then v_n := to_unsigned(63, 12); elsif v_n < 4 then v_n := to_unsigned(4, 12); end if;
                c_nc <= v_n(5 downto 0);
                c_ncw <= resize(v_n(5 downto 0), 11);
                c_nm1 <= resize(v_n(5 downto 0), 11) - 1;
                case to_integer(c_csv) is
                    when 3      => v_n := resize(shift_right(s_lcnt, 3), 12);
                    when 4      => v_n := resize(shift_right(s_lcnt, 4), 12);
                    when others => v_n := resize(shift_right(s_lcnt, 5), 12);
                end case;
                if v_n > 63 then v_n := to_unsigned(63, 12); elsif v_n < 2 then v_n := to_unsigned(2, 12); end if;
                c_nr <= v_n(5 downto 0);
            end if;
            -- glides (1/8 a field), one knob a clock after the zone start: K1 K2 K3 K5 P12, camera strength
            -- (toward K6 while a picture is present, toward 0 while none is)
            if s_zgo = '1' then g_gi <= "001"; elsif g_gi /= 0 then g_gi <= g_gi + 1; end if;
            case to_integer(g_gi) is
                when 1 => g_tg <= unsigned(registers_in(0)); g_cu <= k_1;
                when 2 => g_tg <= unsigned(registers_in(1)); g_cu <= k_2;
                when 3 => g_tg <= unsigned(registers_in(2)); g_cu <= k_3;
                when 4 => g_tg <= unsigned(registers_in(4)); g_cu <= k_5;
                when 5 => g_tg <= unsigned(registers_in(7)); g_cu <= k_p;
                when others =>
                    if s_pres = '1' then g_tg <= unsigned(registers_in(5)); else g_tg <= (others => '0'); end if;
                    g_cu <= k_6e;
            end case;
            g_gd <= g_gi;
            v_d := signed(resize(g_tg, 11)) - signed(resize(g_cu, 11));
            if v_d(10 downto 3) /= 0 and v_d(10 downto 3) /= -1 then g_nw <= unsigned(signed(g_cu) + resize(shift_right(v_d, 3), 10));
            else g_nw <= g_tg; end if;
            case to_integer(g_gd) is      -- g_nw holds the knob of step g_gd - 1
                when 2 => k_1 <= g_nw;
                when 3 => k_2 <= g_nw;
                when 4 => k_3 <= g_nw;
                when 5 => k_5 <= g_nw;
                when 6 => k_p <= g_nw;
                when 7 => k_6e <= g_nw;
                when others => null;
            end case;

            -- K4 Colour: a register under 4 is the label index (program load); else 4 zones of 256 with
            -- hysteresis (a new zone latches 16 counts inside it), the two ends exempt
            s_k4 <= unsigned(registers_in(3));
            if s_k4 < 4 then
                c_col <= s_k4(1 downto 0);
            elsif s_k4(9 downto 8) /= c_col then
                if (s_k4(7 downto 4) /= "0000" and s_k4(7 downto 4) /= "1111")
                   or s_k4(9 downto 8) = "00" or s_k4(9 downto 8) = "11" then
                    c_col <= s_k4(9 downto 8);
                end if;
            end if;

            av(1 to C_AVO) <= av(0 to C_AVO - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked start 2/3 clocks after the source's avid rise, field-latched width)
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
    -- [S] SOURCE (stages 1 .. 5): camera luma, or the oscillator (three drifting sines: along x, along y and
    -- along the diagonal); L = osc + (cam - osc) K6
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_s : unsigned(8 downto 0);
        variable v_l : signed(10 downto 0);
        variable v_m : signed(12 downto 0);
        function f_tri(p : unsigned(11 downto 0)) return unsigned is
        begin
            if p(11) = '1' then return not p(10 downto 4); else return p(10 downto 4); end if;
        end function;
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                o_px <= o_t1; o_pd <= o_ld;
            else
                o_px <= o_px + o_fx; o_pd <= o_pd + o_fd;
            end if;
            if s_zgo = '1' then
                o_ly <= o_t2; o_ld <= o_t3;
                o_t1 <= o_t1 + 3; o_t2 <= o_t2 - 2; o_t3 <= o_t3 + 1;
                case to_integer(c_xs) is          -- wavelengths ~510 / 680 / 1170 virtual px
                    when 2      => o_fx <= to_unsigned(8, 5); o_fy <= to_unsigned(6, 5); o_fd <= to_unsigned(3, 5);
                    when 3      => o_fx <= to_unsigned(12, 5); o_fy <= to_unsigned(9, 5); o_fd <= to_unsigned(5, 5);
                    when others => o_fx <= to_unsigned(16, 5); o_fy <= to_unsigned(14, 5); o_fd <= to_unsigned(7, 5);
                end case;
            elsif s_eol = '1' then
                if c_il = '1' then
                    o_ly <= o_ly + shift_left(resize(o_fy, 12), 1); o_ld <= o_ld + shift_left(resize(o_fd, 12), 1);
                else
                    o_ly <= o_ly + o_fy; o_ld <= o_ld + o_fd;
                end if;
            end if;
            -- 1: three triangle waves (x, y, diagonal); the camera sample
            o_s1 <= f_tri(o_px); o_s2 <= f_tri(o_ly); o_s3 <= f_tri(o_pd);
            s_y8 <= unsigned(data_in.y(9 downto 2));
            -- 2: osc luma 128 + (s1 + s2 + s3 - 190) x 1.25
            v_s := resize(o_s1, 9) + resize(o_s2, 9) + resize(o_s3, 9);
            v_l := signed(resize(v_s, 11)) - 62 + signed(resize(shift_right(v_s, 2), 11));
            if v_l < 0 then o_l <= (others => '0'); elsif v_l > 255 then o_l <= (others => '1');
            else o_l <= unsigned(v_l(7 downto 0)); end if;
            s_ml <= s_y8;
            if s_src = '1' then s_mk <= (others => '0'); else s_mk <= k_6e(9 downto 6); end if;
            -- 3: cam - osc;  4: x K6;  5: L
            s_md <= signed(resize(s_ml, 9)) - signed(resize(o_l, 9));
            s_ol <= o_l;
            v_m := (others => '0');
            if s_mk(3) = '1' then v_m := v_m + shift_left(resize(s_md, 13), 3); end if;
            if s_mk(2) = '1' then v_m := v_m + shift_left(resize(s_md, 13), 2); end if;
            if s_mk(1) = '1' then v_m := v_m + shift_left(resize(s_md, 13), 1); end if;
            if s_mk(0) = '1' then v_m := v_m + resize(s_md, 13); end if;
            s_mp <= v_m;
            s_ol2 <= s_ol; s_ml1 <= s_ml; s_ml2 <= s_ml1;
            if s_mk = 15 then v_l := signed(resize(s_ml2, 11)); else v_l := signed(resize(s_ol2, 11)) + resize(shift_right(s_mp, 4), 11); end if;
            if v_l < 0 then s_ls <= (others => '0'); elsif v_l > 255 then s_ls <= (others => '1');
            else s_ls <= unsigned(v_l(7 downto 0)); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [L] THE KEY.  8-px cell sums; per cell two poles down the screen (fine: 1/4 a line, wide: 1/16) in one block
    -- RAM (read at the cell's first pixel, written after its last); along the line the fine cell value is ramped
    -- between cells and the wide one slewed (1/16 a pixel).  Auto-range: the field's min / max of the fine cells;
    -- threshold at the middle.  Object = fine below t, or wide below tw (the size filter).
    ---------------------------------------------------------------------------
    p_key : process(clk)
        variable v_n : unsigned(11 downto 0);
        variable v_f, v_w : signed(13 downto 0);
        variable v_d : signed(9 downto 0);
        variable v_r : unsigned(8 downto 0);
        variable v_m : unsigned(8 downto 0);
        variable v_h : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            pr_we <= '0';
            l_c1 <= '0'; l_c2 <= l_c1;
            if av(4) = '1' then
                if xd(4)(2 downto 0) = "000" then
                    l_sum <= resize(s_ls, 11);
                    pr_ra <= xd(4)(10 downto 3);
                else
                    l_sum <= l_sum + s_ls;
                end if;
                if xd(4)(2 downto 0) = "111" then
                    -- cell complete: its mean (the poles next clock, the auto-range the clock after)
                    l_mn <= resize(shift_right(l_sum + s_ls, 3), 8);
                    pr_wa <= xd(4)(10 downto 3);
                    l_c1 <= '1';
                elsif l_c1 = '0' then
                    l_acc <= unsigned(signed(l_acc) + resize(l_st, 11));
                end if;
                v_h := signed(resize(l_lw & "0000", 14)) - signed(resize(l_wh, 14));
                v_h := signed(resize(l_wh, 14)) + shift_right(v_h, 4);
                l_wh <= unsigned(v_h(11 downto 0));
            else
                -- blanking: the line's first pixels take the row above's first cell (not the previous line's tail)
                pr_ra <= (others => '0');
                l_acc <= unsigned(pr_f(11 downto 4)) & "000"; l_wh <= unsigned(pr_f(23 downto 12));
                l_st <= (others => '0'); l_fc <= '1';
            end if;
            if l_c1 = '1' then
                v_n := l_mn & "0000";
                if l_top = '1' then
                    v_f := signed(resize(v_n, 14)); v_w := signed(resize(v_n, 14));
                else
                    v_f := signed(resize(unsigned(pr_f(11 downto 0)), 14));
                    v_f := v_f + shift_right(signed(resize(v_n, 14)) - v_f, 2);
                    v_w := signed(resize(unsigned(pr_f(23 downto 12)), 14));
                    v_w := v_w + shift_right(signed(resize(v_n, 14)) - v_w, 4);
                end if;
                pr_we <= '1';
                pr_wd <= std_logic_vector(unsigned(v_w(11 downto 0))) & std_logic_vector(unsigned(v_f(11 downto 0)));
                l_lc <= unsigned(v_f(11 downto 4));
                l_lw <= unsigned(v_w(11 downto 4));
                -- along the line: ramp from the previous cell to this one over the next 8 pixels
                l_fc <= '0';
                if l_fc = '1' then
                    -- first cell of the line: start the ramp and the wide pole on this cell
                    l_acc <= unsigned(v_f(11 downto 4)) & "000";
                    l_st <= (others => '0');
                    l_wh <= unsigned(v_w(11 downto 0));
                else
                    l_acc <= l_lc & "000";
                    l_st <= signed(resize(unsigned(v_f(11 downto 4)), 9)) - signed(resize(l_lc, 9));
                end if;
            end if;
            if l_c2 = '1' then     -- auto-range
                if l_lc < l_lo then l_lo <= l_lc; end if;
                if l_lc > l_hi then l_hi <= l_lc; end if;
            end if;
            if s_eol = '1' then l_top <= '0'; end if;
            if s_zgo = '1' then
                l_top <= '1';
                l_lo <= (others => '1'); l_hi <= (others => '0');
                v_r := resize(l_hi, 9) - resize(l_lo, 9);
                if l_hi < l_lo then v_r := (others => '0'); end if;
                l_rr <= v_r;
                l_rm <= shift_right(resize(l_lo, 9) + resize(l_hi, 9), 1);
            end if;
            -- thresholds (from the latched range): t mid-range, Glass's second step a quarter range darker, the size
            -- filter's 1/8 darker; the root band's scale
            c_t  <= l_rm(7 downto 0);
            c_t2 <= resize(l_rm - shift_right(l_rr, 2), 8);
            c_tw <= resize(l_rm - shift_right(l_rr, 3), 8);
            if l_rr(8 downto 7) /= "00" then c_rs <= "100";
            elsif l_rr(6) = '1' then c_rs <= "011";
            elsif l_rr(5) = '1' then c_rs <= "010";
            elsif l_rr(4) = '1' then c_rs <= "001";
            else c_rs <= "000"; end if;
            -- 6: L, Lw
            l_l <= l_acc(10 downto 3);
            l_w <= l_wh(11 downto 4);
            -- 7: object; the threshold distances
            if l_l < c_t or l_w < c_tw then k_obj(7) <= '1'; else k_obj(7) <= '0'; end if;
            if xd(6)(11 downto 4) = 0 then l_ed <= '1'; else l_ed <= '0'; end if;
            v_d := signed(resize(l_l, 10)) - signed(resize(c_t, 10));
            if v_d < 0 then v_d := -v_d; end if;
            k_rb <= f_sat8(unsigned(v_d));
            v_d := signed(resize(l_l, 10)) - signed(resize(c_t2, 10));
            if v_d < 0 then v_d := -v_d; end if;
            k_gb <= f_sat8(unsigned(v_d));
            -- 8: x 128 / range (shift)
            case to_integer(c_rs) is
                when 4      => k_rbs <= resize(k_rb, 12);                 k_gbs <= resize(k_gb, 12);
                when 3      => k_rbs <= shift_left(resize(k_rb, 12), 1); k_gbs <= shift_left(resize(k_gb, 12), 1);
                when 2      => k_rbs <= shift_left(resize(k_rb, 12), 2); k_gbs <= shift_left(resize(k_gb, 12), 2);
                when 1      => k_rbs <= shift_left(resize(k_rb, 12), 3); k_gbs <= shift_left(resize(k_gb, 12), 3);
                when others => k_rbs <= shift_left(resize(k_rb, 12), 4); k_gbs <= shift_left(resize(k_gb, 12), 4);
            end case;
            -- 9: 15 - |d|
            if k_rbs > 15 or l_ed2 = '1' then k_root(9) <= (others => '0'); else k_root(9) <= 15 - k_rbs(3 downto 0); end if;
            l_ed2 <= l_ed;
            if k_gbs > 15 then k_glas(9) <= (others => '0'); else k_glas(9) <= 15 - k_gbs(3 downto 0); end if;
            k_obj(8 to 9) <= k_obj(7 to 8);
            -- 9 .. 14 in the block-RAM ring (with u)
            k_obj(14) <= z_f(7); k_root(14) <= unsigned(z_f(6 downto 3)); k_glas(14) <= unsigned(z_f(2 downto 0)) & '0';
            k_root(15 to 17) <= k_root(14 to 16);
            k_glas(15 to 17) <= k_glas(14 to 16);
            k_obj(15 to 17) <= k_obj(14 to 16);
        end if;
    end process p_key;
    p_pr : process(clk)
    begin
        if rising_edge(clk) then
            if pr_we = '1' then pr(to_integer(pr_wa)) <= pr_wd; end if;
            pr_rd <= pr(to_integer(pr_ra));
            pr_f <= pr_rd;
        end if;
    end process p_pr;

    ---------------------------------------------------------------------------
    -- [M] pixel counters; the stage-7 line end
    ---------------------------------------------------------------------------
    p_cnt : process(clk)
    begin
        if rising_edge(clk) then
            if g_start = '1' then x0 <= (others => '0'); else x0 <= x0 + 1; end if;
            xd(1) <= x0;
            xd(2 to 7) <= xd(1 to 6);
            s_eol <= av(8) and not av(7);
        end if;
    end process p_cnt;

    ---------------------------------------------------------------------------
    -- [M] COVERAGE (stage 7): object pixels summed per cell segment, then into the column store; on the cell row's
    -- last line the total goes to the coverage map (4 bits: 8 = half the cell, 15 = full)
    ---------------------------------------------------------------------------
    p_acc : process(clk)
        variable v_end, v_last : std_logic;
        variable v_t : unsigned(11 downto 0);
        variable v_o : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            if c_csh = '1' then
                if xd(7)(4 downto 0) = "11111" then v_end := '1'; else v_end := '0'; end if;
            else
                if xd(7)(3 downto 0) = "1111" then v_end := '1'; else v_end := '0'; end if;
            end if;
            case to_integer(c_csv) is
                when 3      => if a_fy(2 downto 0) = "111" then v_last := '1'; else v_last := '0'; end if;
                when 4      => if a_fy(3 downto 0) = "1111" then v_last := '1'; else v_last := '0'; end if;
                when others => if a_fy = "11111" then v_last := '1'; else v_last := '0'; end if;
            end case;
            if k_obj(7) = '1' then v_o := "000001"; else v_o := "000000"; end if;
            ca_we <= '0'; cv_we <= '0';
            if av(7) = '1' then
                if v_end = '1' then
                    if a_fy = 0 then v_t := resize(a_seg + v_o, 12);
                    else v_t := ca_f + a_seg + v_o; end if;
                    a_seg <= (others => '0');
                    if a_k < c_nc then
                        ca_we <= '1'; ca_wa <= a_k; ca_wd <= v_t;
                        if v_last = '1' then
                            cv_we <= '1'; cv_wa <= a_rb + a_k;
                            if c_csh = '1' and c_csv = 5 then       -- 1024 px a cell
                                if v_t(10) = '1' then cv_wd <= x"F"; else cv_wd <= v_t(9 downto 6); end if;
                            elsif c_csh = '1' or c_csv = 5 then     -- 512
                                if v_t(9) = '1' then cv_wd <= x"F"; else cv_wd <= v_t(8 downto 5); end if;
                            elsif c_csv = 4 then                    -- 256
                                if v_t(8) = '1' then cv_wd <= x"F"; else cv_wd <= v_t(7 downto 4); end if;
                            else                                    -- 128
                                if v_t(7) = '1' then cv_wd <= x"F"; else cv_wd <= v_t(6 downto 3); end if;
                            end if;
                        end if;
                    end if;
                    a_k <= a_k + 1;
                    ca_ra <= a_k + 1;
                else
                    a_seg <= a_seg + v_o;
                end if;
            else
                a_k <= (others => '0'); ca_ra <= (others => '0'); a_seg <= (others => '0');
            end if;
            if s_zgo = '1' then
                a_rb <= (others => '0'); a_fy <= (others => '0');
            elsif s_eol = '1' then
                a_fy <= a_fy + 1;
                if v_last = '1' then a_rb <= a_rb + c_ncw; a_fy <= (others => '0'); end if;
            end if;
        end if;
    end process p_acc;
    p_ca : process(clk)
    begin
        if rising_edge(clk) then
            if ca_we = '1' then ca(to_integer(ca_wa)) <= ca_wd; end if;
            ca_rd <= ca(to_integer(ca_ra));
            ca_f <= ca_rd;
        end if;
    end process p_ca;
    p_cv : process(clk)
    begin
        if rising_edge(clk) then
            if cv_we = '1' then cv(to_integer(cv_wa)) <= cv_wd; end if;
            cv_rd <= cv(to_integer(cv_ra));
            cv_f <= cv_rd;
        end if;
    end process p_cv;

    ---------------------------------------------------------------------------
    -- [V] PER-FIELD CONSTANTS (from the zone start; one serial multiplier, one serial divider)
    --   V = P12 (0.86 .. 1.0 breathing, 6.5 s);  reach = (35 + 230 K1)(0.22 + 1.1 V) virtual px (Lightning:
    --   (200 + 420 K1)(0.4 + 0.9 V));  a = Cv 200 / reach (u units a cell, u = 200 at the full reach);
    --   pitch from K3 (24 .. 6 px; Lightning x 3);  widths;  crackle epoch and crawl in real time
    ---------------------------------------------------------------------------
    p_ipx : process(clk)
        variable v_cl : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            case to_integer(c_xs) is
                when 3 => v_cl := "01"; when 4 => v_cl := "10"; when others => v_cl := "00";
            end case;
            f_ix <= s_s8 & v_cl & k_3(9 downto 4);
            f_ipq <= C_KP_IPX(to_integer(f_ix));
            f_ipf <= f_ipq;
        end if;
    end process p_ipx;
    p_fc : process(clk)
        variable v_c : signed(10 downto 0);
        variable v_r : unsigned(11 downto 0);
        variable v_a : unsigned(9 downto 0);
        variable v_b : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- serial multiplier: f_mp = f_ms x f_mb (10 clocks)
            if f_busy = '1' then
                if f_mb(0) = '1' then f_mp <= f_mp + f_ms; end if;
                f_ms <= shift_left(f_ms, 1);
                f_mb <= shift_right(f_mb, 1);
                f_mc <= f_mc + 1;
                if f_mc = 9 then f_busy <= '0'; end if;
            end if;
            if s_zgo = '1' then
                f_st <= to_unsigned(1, 4); c_dn <= '0';
            elsif f_busy = '0' and f_st /= 0 then
                f_st <= f_st + 1;
                case to_integer(f_st) is
                    when 1 =>   -- breathing (triangle LFO, ~6.5 s): V = P12 (220 + tri x 9 / 64) / 256
                        f_lfo <= f_lfo + 168;
                        if f_lfo(15) = '1' then v_b := not f_lfo(14 downto 7); else v_b := f_lfo(14 downto 7); end if;
                        f_ms <= resize(k_p, 20);
                        f_mb <= resize(220 + shift_right(v_b, 3) + shift_right(v_b, 6), 10);
                        f_mp <= (others => '0'); f_mc <= (others => '0'); f_busy <= '1';
                    when 2 =>   -- Vf = 0.22 + 1.1 V (Lightning 0.4 + 0.9 V), Q8
                        f_v <= f_mp(17 downto 8);
                        f_ms <= resize(f_mp(17 downto 8), 20);
                        if s_s8 = '1' then f_mb <= to_unsigned(230, 10); else f_mb <= to_unsigned(282, 10); end if;
                        f_mp <= (others => '0'); f_mc <= (others => '0'); f_busy <= '1';
                    when 3 =>   -- R1 = 35 + 230 K1 (Lightning 200 + 420 K1)
                        if s_s8 = '1' then f_vf <= 102 + f_mp(19 downto 10); else f_vf <= 56 + f_mp(19 downto 10); end if;
                        f_ms <= resize(k_1, 20);
                        if s_s8 = '1' then f_mb <= to_unsigned(420, 10); else f_mb <= to_unsigned(230, 10); end if;
                        f_mp <= (others => '0'); f_mc <= (others => '0'); f_busy <= '1';
                    when 4 =>   -- reach = R1 Vf / 256
                        if s_s8 = '1' then f_ms <= resize(200 + f_mp(19 downto 10), 20);
                        else f_ms <= resize(35 + f_mp(19 downto 10), 20); end if;
                        f_mb <= f_vf;
                        f_mp <= (others => '0'); f_mc <= (others => '0'); f_busy <= '1';
                    when 5 =>
                        if f_mp(17 downto 8) < 12 then f_rch <= to_unsigned(12, 10);
                        else f_rch <= f_mp(17 downto 8); end if;
                        f_dn <= c_cvn; f_dq <= (others => '0'); f_dr <= (others => '0');
                        f_mc <= (others => '0');
                    when 6 =>   -- a = Cv 200 / reach: restoring division, 14 steps
                        v_r := resize(f_dr, 11) & f_dn(13);
                        f_dn <= shift_left(f_dn, 1);
                        if v_r >= resize(f_rch, 12) then
                            f_dr <= resize(v_r - f_rch, 11);
                            f_dq <= f_dq(12 downto 0) & '1';
                        else
                            f_dr <= v_r(10 downto 0);
                            f_dq <= f_dq(12 downto 0) & '0';
                        end if;
                        f_mc <= f_mc + 1;
                        if f_mc /= 13 then f_st <= f_st; end if;
                    when 7 =>
                        if f_dq > 255 then c_a <= to_unsigned(255, 8);
                        elsif f_dq < 6 then c_a <= to_unsigned(6, 8);
                        else c_a <= f_dq(7 downto 0); end if;
                        -- pitch and core width from the table (S8, raster, K3)
                        c_ip <= f_ipf(19 downto 4);
                        c_w1 <= resize(f_ipf(3 downto 0), 6);
                        -- K5 crackle: |K5 - 512| beyond a deadband of 31
                        v_c := signed(resize(k_5, 11)) - 512;
                        if v_c < 0 then v_c := -v_c; end if;
                        if v_c < 31 then f_cm <= (others => '0');
                        else f_cm <= resize(unsigned(v_c) - 31, 9); end if;
                    when 8 =>   -- the crackle epoch and the crawl
                        if f_cm /= 0 then f_ep <= f_ep + 13 + shift_right(resize(f_cm, 11) + shift_left(resize(f_cm, 11), 1), 4); end if;
                        if k_5(9) = '1' then f_cr <= f_cr + shift_right(f_cm, 5);
                        else f_cr <= f_cr - shift_right(f_cm, 5); end if;
                    when 9 =>
                        c_w2 <= c_w1 + shift_left(c_w1, 1) - shift_right(c_w1, 1);
                        c_ep <= f_ep(13 downto 8);
                        c_crw <= f_cr;
                        if f_cm = 0 then c_cc <= "000"; else c_cc <= "011"; end if;
                        -- K2 Branching: wander amplitude, fork share, fork spread (Lightning: bushier)
                        if s_s8 = '1' then
                            c_amp <= "11"; c_fk <= '1' & k_2(9 downto 8); c_fs <= "00";
                        else
                            c_amp <= k_2(9 downto 8); c_fk <= resize(k_2(9 downto 8), 3) + 1; c_fs <= not k_2(9 downto 8);
                        end if;
                        -- field strength thresholds (|g| / 16 in Q5 u a cell against a): 0.3 a, 0.55 a
                        c_f1 <= resize(shift_right(c_a, 1) + shift_right(c_a, 2), 9);
                        c_f2 <= resize(c_a, 9) + shift_right(c_a, 2) + shift_right(c_a, 3);
                        c_b <= f_sat8(resize(c_a, 9) + shift_right(c_a, 2) + shift_right(c_a, 3) + shift_right(c_a, 5));
                        -- arcs above 65 % voltage; glow by voltage
                        if f_v > 665 then
                            v_a := shift_right(f_v - 665, 4) + 3;
                            if v_a > 15 then c_arc <= x"F"; else c_arc <= v_a(3 downto 0); end if;
                        else
                            c_arc <= (others => '0');
                        end if;
                        c_gw <= f_v(9 downto 8);
                        c_dn <= '1';
                        f_st <= (others => '0');
                    when others => f_st <= (others => '0');
                end case;
            end if;
        end if;
    end process p_fc;

    ---------------------------------------------------------------------------
    -- [V] CHAMFER DISTANCE in the vertical blank (after the constants), two clocks a cell.
    --   forward, rows down, cells right:  D = min(seed, left + a, up-left + b, up + a, up-right + b)
    --     seed 0 for cells at least half covered, (8 - cov) a / 16 for partly covered, 255 for empty
    --   backward, rows up, cells left:    D = min(D, right + a, down-right + b, down + a, down-left + b)
    --   A row starts with a lead slot (the window's first read).  Read at slot clock 0 (backward: own D at 0, the
    --   new window cell at 1); a fixed pipeline to the write 7 clocks later; the left neighbour from h_left.
    ---------------------------------------------------------------------------
    p_ch : process(clk)
        variable v_new : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            h_done <= '0';
            t_v(1) <= '0';
            case to_integer(h_st) is
                when 0 =>
                    if h_go = '1' and c_dn = '1' and s_zgo = '0' then
                        h_go <= '0'; h_st <= "001";
                        h_j <= (others => '0'); h_k <= (others => '0'); h_ld <= '1'; h_p <= '0';
                        h_ptr <= (others => '0'); h_wp <= (others => '0');
                    end if;
                when 1 =>          -- forward
                    h_p <= not h_p;
                    if h_p = '0' then
                        t_v(1) <= '1'; t_l(1) <= h_ld; t_b(1) <= '0';
                        cv_ra <= h_ptr;
                        if h_ld = '1' then
                            h_ra <= h_ptr - c_ncw;
                            if h_j /= 0 then t_n(1) <= '1'; else t_n(1) <= '0'; end if;
                        else
                            h_ra <= h_ptr - c_nm1;
                            if h_j /= 0 and h_k /= c_nc - 1 then t_n(1) <= '1'; else t_n(1) <= '0'; end if;
                        end if;
                    else
                        if h_ld = '1' then
                            h_ld <= '0';
                        elsif h_k = c_nc - 1 then
                            h_k <= (others => '0');
                            if h_j = c_nr - 1 then
                                h_st <= "010"; h_dc <= (others => '0');     -- h_ptr = the last cell
                            else
                                h_j <= h_j + 1; h_ld <= '1'; h_ptr <= h_ptr + 1;
                            end if;
                        else
                            h_k <= h_k + 1; h_ptr <= h_ptr + 1;
                        end if;
                    end if;
                when 2 =>          -- drain the forward writes; set up the backward walk
                    h_dc <= h_dc + 1;
                    if h_dc = 11 then
                        h_st <= "011"; h_p <= '0'; h_ld <= '1';
                        h_k <= c_nc - 1; h_wp <= h_ptr;
                    end if;
                when 3 =>          -- backward
                    h_p <= not h_p;
                    if h_p = '0' then
                        t_v(1) <= '1'; t_l(1) <= h_ld; t_b(1) <= '1';
                        if h_ld = '1' then
                            h_ra <= h_ptr + c_ncw;
                            if h_j /= c_nr - 1 then t_n(1) <= '1'; else t_n(1) <= '0'; end if;
                        else
                            h_ra <= h_ptr;
                            if h_j /= c_nr - 1 and h_k /= 0 then t_n(1) <= '1'; else t_n(1) <= '0'; end if;
                        end if;
                    else
                        h_ra <= h_ptr + c_nm1;        -- the down-left cell (ignored on a lead slot)
                        if h_ld = '1' then
                            h_ld <= '0';
                        elsif h_k = 0 then
                            if h_j = 0 then
                                h_st <= "100"; h_dc <= (others => '0');
                            else
                                h_j <= h_j - 1; h_k <= c_nc - 1; h_ld <= '1'; h_ptr <= h_ptr - 1;
                            end if;
                        else
                            h_k <= h_k - 1; h_ptr <= h_ptr - 1;
                        end if;
                    end if;
                when others =>     -- drain the backward writes
                    h_dc <= h_dc + 1;
                    if h_dc = 11 then h_st <= "000"; h_done <= '1'; end if;
            end case;
            -- a new field restarts it; active video arriving first (an odd source) stops it where it got
            if s_zgo = '1' then h_go <= '1'; h_st <= "000"; end if;
            if av(0) = '1' and h_st /= 0 then h_st <= "000"; end if;

            -- the pipeline: t(1) beside the address register, the RAM data in dm_f at 3
            t_v(2 to 7) <= t_v(1 to 6); t_l(2 to 7) <= t_l(1 to 6);
            t_n(2 to 7) <= t_n(1 to 6); t_b(2 to 7) <= t_b(1 to 6);
            -- 3: forward: the new window cell; backward: own D.  The seed from the coverage
            if t_v(3) = '1' then h_q1 <= dm_f; end if;
            if cv_f >= 8 then h_sd <= (others => '0');
            elsif cv_f = 0 then h_sd <= (others => '1');
            elsif cv_f(2) = '1' then h_sd <= shift_right(c_a, 3);                     -- (8 - cov) a / 16, coarse
            else h_sd <= shift_right(c_a, 2) + shift_right(c_a, 3);
            end if;
            -- 4: candidates; slide the window
            if t_v(4) = '1' then
                if t_n(4) = '0' then v_new := (others => '1');
                elsif t_b(4) = '0' then v_new := h_q1;
                else v_new := dm_f; end if;
                h_nb <= f_add8(v_new, c_b);
                if t_b(4) = '0' then h_base <= h_sd; else h_base <= h_q1; end if;
                h_w0b <= f_add8(h_w0, c_b);
                h_w1a <= f_add8(h_w1, c_a);
                if t_l(4) = '1' then h_w0 <= (others => '1'); else h_w0 <= h_w1; end if;
                h_w1 <= v_new;
            end if;
            -- 5, 6: minima; the left neighbour + a
            h_p1 <= f_min8(h_base, h_nb);
            h_p2 <= f_min8(h_w0b, h_w1a);
            h_pre <= f_min8(h_p1, h_p2);
            h_s <= f_add8(h_left, c_a);
            -- 7: the recurrence; write
            dm_we <= '0';
            if t_v(7) = '1' then
                if t_l(7) = '1' then
                    h_left <= (others => '1');
                else
                    h_left <= f_min8(h_pre, h_s);
                    dm_we <= '1'; dm_wa <= h_wp; dm_wd <= f_min8(h_pre, h_s);
                    if t_b(7) = '1' then h_wp <= h_wp - 1; else h_wp <= h_wp + 1; end if;
                end if;
            end if;
        end if;
    end process p_ch;
    p_dm : process(clk)
    begin
        if rising_edge(clk) then
            if dm_we = '1' then dm(to_integer(dm_wa)) <= dm_wd; end if;
            if h_st /= 0 then dm_rd <= dm(to_integer(h_ra)); else dm_rd <= dm(to_integer(d_ra)); end if;
            dm_f <= dm_rd;
        end if;
    end process p_dm;

    ---------------------------------------------------------------------------
    -- [D] DISPLAY (stage-7 frame).  Grid points at cell centres.  A column job reads rows j, j + 1 of column kk and
    -- lerps them by the line's fy (one product); at each crossing the distance ramps toward the next column (Q5),
    -- and so does the vertical slope; the horizontal slope is the column difference.  The arc jag knots ride along.
    ---------------------------------------------------------------------------
    p_disp : process(clk)
        variable v_cross, v_wrap : std_logic;
        variable v_k : unsigned(5 downto 0);
        variable v_c : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- rows for the next line (cell centres at Cv / 2)
            case to_integer(c_csv) is
                when 3      => if d_fy(2 downto 0) = "111" then v_wrap := '1'; else v_wrap := '0'; end if;
                when 4      => if d_fy(3 downto 0) = "1111" then v_wrap := '1'; else v_wrap := '0'; end if;
                when others => if d_fy = "11111" then v_wrap := '1'; else v_wrap := '0'; end if;
            end case;
            if s_zgo = '1' then
                d_neg <= '1'; d_j <= (others => '0'); d_rb0 <= (others => '0'); d_rb1 <= (others => '0');
                case to_integer(c_csv) is
                    when 3 => d_fy <= "00100"; when 4 => d_fy <= "01000"; when others => d_fy <= "10000";
                end case;
                b_cnt <= (others => '0'); b_row <= (others => '0');
            elsif s_eol = '1' then
                d_fy <= d_fy + 1;
                if v_wrap = '1' then
                    d_fy <= (others => '0');
                    if d_neg = '1' then
                        d_neg <= '0';
                        d_rb1 <= c_ncw;
                    else
                        d_j <= d_j + 1;
                        d_rb0 <= d_rb1;
                        if d_j + 2 < c_nr then d_rb1 <= d_rb1 + c_ncw; end if;
                    end if;
                end if;
                -- arc rows
                b_cnt <= b_cnt + 1;
                if b_cnt = c_sb - 1 then b_cnt <= (others => '0'); b_row <= b_row + 1; end if;
            end if;
            r_dy <= signed(resize(b_cnt, 8)) - signed(resize(shift_right(c_sb, 1), 8));
            b_h <= (b_row & "00") + (c_ep(2 downto 0) & c_ep(5 downto 1)) + (b_row(3 downto 0) & b_row(5 downto 2));
            if s_eol = '1' then
                b_on <= b_h(2) xor b_h(5) xor b_row(0);
                b_p1 <= b_h(6 downto 0) & b_h(7); b_p2 <= (b_h(3 downto 0) & b_h(7 downto 4)) xor x"5A";
            end if;
            -- the job: 1, 2 addresses; 4, 5 data; 6 difference; 7 product; 8 the column's values
            if s_eol = '1' or s_zgo = '1' or h_done = '1' then
                d_job <= "0001"; d_kk <= (others => '0'); d_pre <= '1';
            elsif d_job = 8 then
                d_job <= (others => '0');
            elsif d_job /= 0 then
                d_job <= d_job + 1;
            end if;
            if d_kk >= c_nc then v_k := c_nc - 1; else v_k := d_kk; end if;
            if d_job = 1 then d_ra <= d_rb0 + v_k; elsif d_job = 2 then d_ra <= d_rb1 + v_k; end if;
            if d_job = 4 then d_a <= dm_f; end if;
            if d_job = 5 then d_b <= dm_f; end if;
            if d_job = 6 then d_df <= signed(resize(d_b, 9)) - signed(resize(d_a, 9)); end if;
            if d_neg = '1' then
                d_pr <= (others => '0');
            else
                d_pr <= resize(d_df * signed('0' & d_fy), 15);
            end if;
            -- the pixel side: crossing just before each cell centre
            if c_csh = '1' then
                if xd(7)(4 downto 0) = "01111" then v_cross := '1'; else v_cross := '0'; end if;
            else
                if xd(7)(3 downto 0) = "0111" then v_cross := '1'; else v_cross := '0'; end if;
            end if;
            if av(7) = '0' then
                -- before the first crossing: column 0 flat
                d_acc <= resize(d_cc, 15); d_stp <= (others => '0');
                d_gac <= resize(d_gc & "00000", 14); d_gst <= (others => '0');
                d_gx <= d_cn - d_cc;
            elsif v_cross = '1' then
                d_acc <= resize(d_cc, 15);
                d_gac <= resize(d_gc & "00000", 14);
                if c_csh = '1' then
                    d_stp <= shift_right(resize(d_cn - d_cc, 15), 5);
                    d_gst <= resize(d_gn - d_gc, 14);
                else
                    d_stp <= shift_right(resize(d_cn - d_cc, 15), 4);
                    d_gst <= shift_left(resize(d_gn - d_gc, 14), 1);
                end if;
                d_gx <= d_cn - d_cc;
                d_cc <= d_cn; d_gc <= d_gn;
                d_job <= "0001";
            else
                d_acc <= d_acc + d_stp;
                d_gac <= d_gac + d_gst;
            end if;
            if d_job = 8 then
                case to_integer(c_csv) is
                    when 3      => v_c := signed(resize(d_a & "00000", 14)) + resize(shift_left(d_pr, 2), 14);
                    when 4      => v_c := signed(resize(d_a & "00000", 14)) + resize(shift_left(d_pr, 1), 14);
                    when others => v_c := signed(resize(d_a & "00000", 14)) + resize(d_pr, 14);
                end case;
                d_cn <= v_c;
                if d_neg = '1' then d_gn <= (others => '0'); else d_gn <= d_df; end if;
                d_kk <= d_kk + 1;
                if d_pre = '1' then
                    d_cc <= d_cn; d_gc <= d_gn;
                    if d_kk = 1 then d_pre <= '0'; else d_job <= "0001"; end if;
                end if;
            end if;
        end if;
    end process p_disp;

    ---------------------------------------------------------------------------
    -- [G] FIELD at stages 8 .. 11: u, the orientation (8 sectors of the slope), the field strength
    ---------------------------------------------------------------------------
    p_fld : process(clk)
        variable v_m : unsigned(2 downto 0);
        variable v_e : signed(11 downto 0);
        variable v_j : signed(11 downto 0);
        variable v_z : unsigned(5 downto 0);
        variable v_y : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- 8: u and the slopes
            if d_acc < 0 then u_d(8) <= (others => '0');
            elsif d_acc(14 downto 13) /= "00" then u_d(8) <= (others => '1');
            else u_d(8) <= unsigned(d_acc(12 downto 5)); end if;
            u_d(9) <= u_d(8);
            u_d(14) <= unsigned(z_f(15 downto 8));
            u_d(15 to 17) <= u_d(14 to 16);
            g_gx <= d_gx;
            g_gy <= d_gac;
            -- 9: fold to [0, pi); magnitudes / 16
            if g_gy < 0 then g_ay <= unsigned(-g_gy(13 downto 4)); else g_ay <= unsigned(g_gy(13 downto 4)); end if;
            if g_gx < 0 then g_ax <= unsigned(-g_gx(13 downto 4)); else g_ax <= unsigned(g_gx(13 downto 4)); end if;
            if g_gy < 0 then
                if g_gx > 0 then g_neg <= '1'; else g_neg <= '0'; end if;
            else
                if g_gx < 0 then g_neg <= '1'; else g_neg <= '0'; end if;
            end if;
            -- 10: sector within the quadrant (11.25, 33.75, 56.25, 78.75 deg); magnitude
            v_m := "000";
            if shift_left(resize(g_ay, 16), 6) > shift_left(resize(g_ax, 16), 4) - shift_left(resize(g_ax, 16), 2) + resize(g_ax, 16) then v_m := v_m + 1; end if;
            if shift_left(resize(g_ay, 12), 1) + resize(g_ay, 12) > shift_left(resize(g_ax, 12), 1) then v_m := v_m + 1; end if;
            if shift_left(resize(g_ay, 12), 1) > shift_left(resize(g_ax, 12), 1) + resize(g_ax, 12) then v_m := v_m + 1; end if;
            if resize(g_ay, 13) > shift_left(resize(g_ax, 13), 2) + resize(g_ax, 13) then v_m := v_m + 1; end if;
            if g_neg = '1' then g_k <= "000" - v_m; else g_k <= v_m; end if;
            g_mag <= resize(g_ax, 11) + g_ay;
            -- 11: field strength 0..3 (|gx| + |gy|: 0.36 a, 0.66 a, x 1.2 for the L1 norm)
            if g_mag > resize(c_f2, 11) then g_fg(11) <= x"3";
            elsif g_mag > resize(c_f1, 11) then g_fg(11) <= x"2";
            elsif g_mag > resize(shift_right(c_f1, 1), 11) then g_fg(11) <= x"1";
            else g_fg(11) <= x"0"; end if;
            g_fg(12 to 17) <= g_fg(11 to 16);
            -- arcs: the bolt's line in its row = two triangle zigzags along x (64 and 256 px), phased per row / epoch
            v_z := xd(7)(5 downto 0) + b_p1(5 downto 0);
            if v_z(5) = '1' then r_z1 <= "000" & not v_z(4 downto 0); else r_z1 <= "000" & v_z(4 downto 0); end if;
            v_y := xd(7)(7 downto 0) + b_p2;
            if v_y(7) = '1' then r_z2 <= "000" & not v_y(6 downto 2); else r_z2 <= "000" & v_y(6 downto 2); end if;
            case to_integer(c_csv) is     -- +-15 lines at HD, +-8 / +-4 at SD
                when 3      => v_j := signed(resize(shift_right(r_z1 + r_z2, 3), 12)) - 4;
                when 4      => v_j := signed(resize(shift_right(r_z1 + r_z2, 2), 12)) - 8;
                when others => v_j := signed(resize(shift_right(r_z1 + r_z2, 1), 12)) - 15;
            end case;
            v_e := resize(r_dy, 12) - v_j;
            if v_e < 0 then v_e := -v_e; end if;
            r_e <= f_sat8(unsigned(v_e));
            if r_e <= 1 then r_hit(9) <= '1'; else r_hit(9) <= '0'; end if;
            if r_e <= 4 then r_hal(9) <= '1'; else r_hal(9) <= '0'; end if;
            r_hit(10 to 17) <= r_hit(9 to 16);
            r_hal(10 to 17) <= r_hal(9 to 16);
        end if;
    end process p_fld;

    ---------------------------------------------------------------------------
    -- [Q] STRIPE COORDINATE: x' = x / P per pixel, y' per line (Q8 stripes); q = (cx x' + sy y') / 16 + crawl
    ---------------------------------------------------------------------------
    p_q : process(clk)
        variable v_a, v_b : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            if av(7) = '0' then q_xq <= (others => '0'); else q_xq <= q_xq + c_ip; end if;
            if s_zgo = '1' then
                q_yq <= (others => '0');
            elsif s_eol = '1' then
                if c_il = '1' then q_yq <= q_yq + shift_left(resize(c_ip, 28), 1);
                else q_yq <= q_yq + c_ip; end if;
            end if;
            q_xd(8) <= signed(q_xq(27 downto 8));
            q_xd(9 to 10) <= q_xd(8 to 9);
            -- 11: the products by the sector's coefficients, by shift-add (6, 11, 15, 16); x' per pixel, y' per line
            v_a := q_xd(10); v_b := signed(q_yq(27 downto 8));
            q_x6  <= shift_left(v_a, 2) + shift_left(v_a, 1);
            q_x11 <= shift_left(v_a, 3) + shift_left(v_a, 1) + v_a;
            q_x15 <= shift_left(v_a, 4) - v_a;
            q_x16 <= shift_left(v_a, 4);
            q_y6  <= shift_left(v_b, 2) + shift_left(v_b, 1);
            q_y11 <= shift_left(v_b, 3) + shift_left(v_b, 1) + v_b;
            q_y15 <= shift_left(v_b, 4) - v_b;
            q_y16 <= shift_left(v_b, 4);
            q_k12 <= g_k;
            -- 12: pick by the sector: across = -16 sin x + 16 cos y
            case to_integer(q_k12) is
                when 0      => v_a := (others => '0');
                when 1 | 7  => v_a := q_x6;
                when 2 | 6  => v_a := q_x11;
                when 3 | 5  => v_a := q_x15;
                when others => v_a := q_x16;
            end case;
            q_px <= -v_a;
            case to_integer(q_k12) is
                when 0      => v_b := q_y16;
                when 1 | 7  => v_b := q_y15;
                when 2 | 6  => v_b := q_y11;
                when 3 | 5  => v_b := q_y6;
                when others => v_b := (others => '0');
            end case;
            if q_k12 > 4 then q_py <= -v_b; else q_py <= v_b; end if;
            q_k13 <= q_k12;
            -- 13: q (Q8) + crawl
            v_a := q_px + q_py;
            q_q <= v_a(19 downto 4) + signed(c_crw);
        end if;
    end process p_q;

    ---------------------------------------------------------------------------
    -- [E] THE STREAMER (stages 14 .. 17).  Stripe i = q's integer part: its hash deals reach, brightness, centre
    -- jitter, wander phase, fork and tip; the crackle's members take the epoch into the hash.  Wander: two
    -- triangle waves along the distance, growing from the root (K2).  Fork: a branch leaving the stem past half
    -- its reach.  Three-level profiles (core, halo); a spark at the tip.  S7 Negative: short round tufts.
    -- The fur: stripes three times finer, short, straight.
    ---------------------------------------------------------------------------
    p_ev : process(clk)
        variable v_i : unsigned(7 downto 0);
        variable v_key : unsigned(11 downto 0);
        variable v_t : unsigned(7 downto 0);
        variable v_w : signed(10 downto 0);
        variable v_c : signed(7 downto 0);
        variable v_sp : unsigned(7 downto 0);
        variable v_r : unsigned(7 downto 0);
        variable v_uf : unsigned(7 downto 0);
        variable v_l : unsigned(3 downto 0);
        variable v_q3 : signed(15 downto 0);
        variable v_p : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- E1 (14): hashes, offsets in the stripe (Q6, centred)
            v_i := unsigned(q_q(15 downto 8));
            v_key := v_i & q_k13 & '0';
            if (v_i(2 downto 0) xor v_i(5 downto 3) xor q_k13) < c_cc then
                v_key := v_key xor (c_ep & "000000");
            end if;
            e_h <= f_h12(v_key);
            e_dq <= signed('0' & unsigned(q_q(7 downto 2))) - 32;
            v_q3 := q_q + shift_left(q_q, 1);
            v_i := unsigned(v_q3(15 downto 8));
            e_hf <= resize((v_i(3 downto 0) + v_i(7 downto 4)) xor ('0' & q_k13) xor (c_ep(1 downto 0) & "00"), 12);
            e_dqf <= signed('0' & unsigned(v_q3(7 downto 2))) - 32;
            -- E2 (15): reach, flags; wander = tri(2u + phase) + tri(8u + phase2) / 2, x u / 32
            v_r := C_KP_RCH(to_integer(e_h(3 downto 0)));
            e_r <= v_r;
            e_br <= e_h(4);
            -- fork spread precomputed here (u_d(14) is this pixel's u; E3 sees it as u_d(15))
            v_uf := shift_right(v_r, 1);
            if e_h(10 downto 8) < c_fk and u_d(14) > v_uf then
                case to_integer(c_fs) is
                    when 0      => v_sp := u_d(14) - v_uf;
                    when 1      => v_sp := shift_right(u_d(14) - v_uf, 1);
                    when 2      => v_sp := shift_right(u_d(14) - v_uf, 2);
                    when others => v_sp := shift_right(u_d(14) - v_uf, 3);
                end case;
                if v_sp > 40 then v_sp := to_unsigned(40, 8); end if;
                e_fo <= '1';
            else
                v_sp := (others => '0');
                e_fo <= '0';
            end if;
            if e_h(7) = '1' then e_sp <= signed(resize(v_sp(5 downto 0), 8));
            else e_sp <= not signed(resize(v_sp(5 downto 0), 8)); end if;
            e_tp <= e_h(11);
            e_ev <= e_h(5) or not s_s8;                 -- Lightning: half the stripes
            v_t := shift_left(u_d(14), 1) + (e_h(11 downto 6) & "00");
            v_w := signed(resize(f_abs7(signed(v_t xor x"80")), 11)) - 64;
            v_t := shift_left(u_d(14), 3) + (e_h(5 downto 0) & "00");
            v_w := v_w + shift_right(signed(resize(f_abs7(signed(v_t xor x"80")), 11)) - 64, 1);
            v_p := resize(v_w * signed('0' & u_d(14)(7 downto 5)), 14);
            case to_integer(c_amp) is
                when 0      => e_wn <= resize(shift_right(v_p, 6), 10);
                when 1      => e_wn <= resize(shift_right(v_p, 5), 10);
                when 2      => e_wn <= resize(shift_right(v_p, 4), 10);
                when others => e_wn <= resize(shift_right(v_p, 3), 10);
            end case;
            e_dq2 <= resize(e_dq, 8) - signed(resize(e_h(1 downto 0) & "00", 8)) + 6;
            e_rf <= shift_right(C_KP_RCH(to_integer(e_hf(3 downto 0))), 2) + 10;
            e_adf <= f_abs7(resize(e_dqf, 8));
            -- E3 (16): wander applied (K2 amplitude, pre-shifted in E2); |offset|; gate; fork branch
            v_c := e_dq2 + resize(e_wn, 8);
            if v_c > 30 then v_c := to_signed(30, 8); elsif v_c < -30 then v_c := to_signed(-30, 8); end if;
            e_ad <= f_abs7(v_c);
            if u_d(15) < e_r and e_ev = '1' then e_gt <= '1'; else e_gt <= '0'; end if;
            if e_fo = '1' then e_ab <= f_abs7(v_c + e_sp);
            else e_ab <= (others => '1'); end if;
            e_fd <= e_r - u_d(15);
            e_tip <= e_tp;
            e_br3 <= e_br;
            if u_d(15) < e_rf then e_gtf <= '1'; else e_gtf <= '0'; end if;
            -- E4 (17): levels
            if s_s7 = '1' then
                -- Negative: round tufts on the outline, a quarter of the reach
                if u_d(16) < shift_right(e_fd + u_d(16), 2) and e_ad < c_w2 + shift_left(c_w1, 1) then v_l := x"C";
                elsif u_d(16) < shift_right(e_fd + u_d(16), 1) and e_ad < c_w2 then v_l := x"5";
                else v_l := x"0"; end if;
            else
                if e_ad < c_w1 or e_ab < c_w1 then v_l := x"F";
                elsif e_ad < c_w2 or e_ab < c_w2 then v_l := x"5";
                else v_l := x"0"; end if;
                if e_tip = '1' and e_fd < 8 and e_ad < c_w2 then v_l := x"F"; end if;
                if e_gt = '0' then v_l := x"0"; end if;
            end if;
            if e_ev = '0' then e_i <= x"0";
            elsif e_br3 = '1' then e_i <= v_l;
            else e_i <= ('0' & v_l(3 downto 1)) + shift_right(v_l, 2); end if;
            if e_gtf = '1' and e_adf < c_w1 + shift_right(c_w1, 1) and s_s8 = '0' then e_if <= x"7";
            else e_if <= x"0"; end if;
        end if;
    end process p_ev;

    ---------------------------------------------------------------------------
    -- [C] COLOUR (stages 18 .. 24): level = streamer + fur + root line + glow + arc (31 max); the colourizer by the
    -- distance (inside the object: the body colour, its contour faint or glowing with Glass); x level; grain
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_l : unsigned(6 downto 0);
        variable v_g, v_e : unsigned(3 downto 0);
        variable v_c : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- 18: partial levels (the glow by the distance; the streamers dimmed by the field strength in the gap)
            if s_s10 = '0' then
                v_g := C_KP_GLW(to_integer(u_d(17)(7 downto 2)));
                if c_gw = 0 then v_g := shift_right(v_g, 1); end if;
            else
                v_g := (others => '0');
            end if;
            case to_integer(g_fg(17)) is
                when 0      => v_e := shift_right(e_i, 2);
                when 1      => v_e := shift_right(e_i, 1);
                when others => v_e := e_i;
            end case;
            c_s1 <= resize(v_e, 5) + e_if;
            c_s2 <= resize(v_g, 5) + k_root(17);
            if s_s9 = '1' then c_s3 <= resize(k_glas(17), 5) + 3 + shift_right(k_root(17), 1);
            else c_s3 <= resize(shift_right(k_glas(17), 2), 5) + shift_right(k_root(17), 1); end if;
            c_ob <= k_obj(17);
            if b_on = '1' and c_arc /= 0 and g_fg(17) < 2 and u_d(17) < 230 then
                c_ah <= r_hit(17); c_al <= r_hal(17);
            else
                c_ah <= '0'; c_al <= '0';
            end if;
            if k_root(17) > 8 then c_wh <= '1'; else c_wh <= '0'; end if;
            c_u <= u_d(17)(7 downto 2);
            -- 19: level (15 max) and palette index (inside the object: the body colour; root and bolt: white-hot)
            if c_ob = '1' then
                v_l := resize(c_s3, 7);
                m_ix <= to_unsigned(20, 6);
            else
                v_l := resize(c_s1, 7) + c_s2;
                if c_ah = '1' then v_l := v_l + c_arc + 8;
                elsif c_al = '1' then v_l := v_l + shift_right(c_arc, 1); end if;
                if c_wh = '1' or c_ah = '1' then m_ix <= (others => '0'); else m_ix <= c_u; end if;
            end if;
            if v_l > 15 then m_lv <= (others => '1'); else m_lv <= v_l(3 downto 0); end if;
            -- 19: palette read; 20 data
            m_pal <= C_KP_PAL(to_integer(c_col & m_ix));
            m_pf <= m_pal;
            m_lvd(19) <= m_lv; m_lvd(20) <= m_lvd(19);
            -- 21: x level
            m_y <= m_pf(23 downto 16) * m_lvd(20);
            m_cr <= resize((signed(resize(m_pf(15 downto 8), 9)) - 128) * signed('0' & m_lvd(20)), 13);
            m_cb <= resize((signed(resize(m_pf(7 downto 0), 9)) - 128) * signed('0' & m_lvd(20)), 13);
            m_gr <= m_gr(14 downto 0) & (m_gr(15) xor m_gr(13) xor m_gr(12) xor m_gr(10));
            -- 22: scale (level 15 = the palette at full: Y <= 750, |C| <= 480), grain
            m_y2 <= resize(shift_right(m_y, 2) + 64 + m_gr(2 downto 0), 10);
            v_c := shift_right(m_cr, 2) + 512;
            m_u2 <= unsigned(v_c(9 downto 0));
            v_c := shift_right(m_cb, 2) + 512;
            m_v2 <= unsigned(v_c(9 downto 0));
            -- 23 -> 24: gate (the hardware's convention: U carries Cr, V carries Cb)
            if av(C_F - 1) = '0' then
                s_yF <= to_unsigned(64, 10); s_uF <= to_unsigned(512, 10); s_vF <= to_unsigned(512, 10);
            else
                s_yF <= m_y2; s_uF <= m_u2; s_vF <= m_v2;
            end if;
        end if;
    end process p_col;

    ---------------------------------------------------------------------------
    -- [F] Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent 8-sums, resynced to 7 x neutral +
    -- the first active pixel), luma [1 2 1]/4 at the same centre, the blanking gate
    ---------------------------------------------------------------------------
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= cring(to_integer(s_dr));
            cring(to_integer(s_dp)) <= std_logic_vector(s_uF(9 downto 2)) & std_logic_vector(s_vF(9 downto 2));
            s_fa <= s_qa;
        end if;
    end process p_cring;

    -- stages 9 -> 14 of the distance and the key bits: a 16-deep block-RAM ring (read 3 behind the write + two registers)
    z_w <= std_logic_vector(u_d(9)) & k_obj(9) & std_logic_vector(k_root(9)) & std_logic_vector(k_glas(9)(3 downto 1));
    p_kr : process(clk)
    begin
        if rising_edge(clk) then
            kr(to_integer(s_dp)) <= z_w;
            kr_ra <= s_dp + 14;
            z_q <= kr(to_integer(kr_ra));
            z_f <= z_q;
        end if;
    end process p_kr;

    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_bah <= s_bah(6 downto 0) & av(C_F - 1);
            yd(1) <= s_yF;
            for k in 2 to 5 loop yd(k) <= yd(k - 1); end loop;
            if s_bah = "00000000" then
                s_bau <= to_unsigned(896, 11) + s_uF(9 downto 2); s_bav <= to_unsigned(896, 11) + s_vF(9 downto 2);
            else
                s_bau <= s_bau + s_uF(9 downto 2) - unsigned(s_fa(15 downto 8));
                s_bav <= s_bav + s_vF(9 downto 2) - unsigned(s_fa(7 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_s := resize(yd(5), 12) + shift_left(resize(yd(4), 12), 1) + resize(yd(3), 12);
            s_y1 <= v_s(11 downto 2);
            v_s := resize(s_bau, 12) + s_baud; s_u2 <= v_s(11 downto 2);
            v_s := resize(s_bav, 12) + s_bavd; s_v2 <= v_s(11 downto 2);
            s_y2 <= s_y1;
            s_y3 <= s_y2; s_u3 <= s_u2; s_v3 <= s_v2;
            if av(C_AVO - 1) = '1' then
                s_y4 <= s_y3; s_u4 <= s_u3; s_v4 <= s_v3;
            else
                s_y4 <= to_unsigned(64, 10); s_u4 <= to_unsigned(512, 10); s_v4 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y4);
    data_out.u       <= std_logic_vector(s_u4);
    data_out.v       <= std_logic_vector(s_v4);
    data_out.hsync_n <= sy_f(0);
    data_out.vsync_n <= sy_f(1);
    data_out.field_n <= sy_f(2);
    data_out.avid    <= av(C_AVO);
end architecture kirlian;
