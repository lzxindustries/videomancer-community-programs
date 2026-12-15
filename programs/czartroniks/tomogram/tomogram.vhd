-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Tomogram v0.1.0 -- Tenbit 2: a moving plane cut through a three-dimensional fold fractal (the Menger sponge
-- family), as a CT scan.
--
-- The machine ("digit sponge", an exact multiply-free form of the kaleidoscopic IFS):
--   per field   the plane: p = O + x dU + y dV (O, dU, dV from tilt, the in-plane sway, zoom, slice, the mode's
--               anchor, through one serial multiplier); per-level line thresholds T_k and alpha tables
--               (Nyquist from the hole size in pixels, depth from P12); the cut eps (K5) and the camera mean
--   per line    three 30-bit line-start DDAs
--   per pixel   three 30-bit DDAs, h = p mod 1 (the periodic lattice of solids is the free wrap); 8 levels:
--               s = 2h + (base 3 ? h : 0), digit = top bits, h' = the low bits; per axis a signed class distance
--               u (+ eps, per pixel: the camera), class = u >= 0, removed iff MASK_k[# class axes]; walls
--               (|u| < T_k where the axis's class flips the mask) give hairlines, relief bands and their facing;
--               the state (removal level r, edge level e, ghost level r2, relief) -> palette ROM -> the shell
--   stored      palette ROM (1024 x 32), sine and exp2 ROMs, camera cells, output rings, vertical-mix stores
--
--   K1  Mode     Sponge / Tetra / Octa / Cross / Dust / Snow / Vicsek / Lattice (8 control words)
--   K2  Slice    the plane's offset along its normal (scaled by 1/zoom)
--   K3  Tilt     axis-aligned (carpets) .. the body diagonal (triangles, stars)
--   K4  Zoom     27x logarithmic about the mode's anchor
--   K5  Cut      the class threshold: holes shrink .. canonical (centre) .. holes swell and merge
--   K6  Camera   luma (AC-coupled) opens / closes the holes per pixel at every level
--   S7  Render   Solid / Lines        S8  Light  Flat / Relief      S9  Invert  Solid / Void
--   S10 Palette  Mineral / Thermal    S11 Source Video / Osc
--   P12 DEPTH    recursion depth: levels 1-2 (bold shapes) .. lace to the pixel
--
-- Shell (heirloom/lozenge -> onevolt/gyre): generated avid, one latency (C_LAT 24), the slewed camera path,
-- output conditioning (luma [1 2 1], chroma one 9-tap box with the per-line resync: the Tenbit relaxation of
-- 2026-11-26), vertical mix, blanking gate, virtual-1080 coordinates.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.tomogram_pkg.all;
use work.all;

architecture tomogram of program_top is
    constant C_LAT : integer := 24;   -- = processing_delay_clks (the output register is stage C_LAT + 1)

    -- the Osc lattice's line step: (ys x 121) >> 8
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
    -- virtual lines per field line (Q8)
    function f_ys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 11);
            when 4          => return to_unsigned(576, 11);
            when 8          => return to_unsigned(960, 11);
            when 12         => return to_unsigned(480, 11);
            when 5 | 6 | 14 => return to_unsigned(384, 11);
            when 1 | 2 | 10 => return to_unsigned(512, 11);
            when others     => return to_unsigned(256, 11);
        end case;
    end function;
    -- camera mean: 2^24 / (cells per field)
    function f_rc(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(777, 18);
            when 4          => return to_unsigned(388, 18);
            when 8          => return to_unsigned(647, 18);
            when 12         => return to_unsigned(324, 18);
            when 5 | 6 | 14 => return to_unsigned(146, 18);
            when 1 | 2 | 10 => return to_unsigned(129, 18);
            when others     => return to_unsigned(65, 18);
        end case;
    end function;
    -- log2 (Q8) of the mode's coarser sampling step in virtual px (max of x, y): the Nyquist fade's offset
    function f_lm(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(551, 10);
            when 4          => return to_unsigned(300, 10);
            when 8          => return to_unsigned(488, 10);
            when 12         => return to_unsigned(256, 10);
            when 5 | 6 | 14 => return to_unsigned(150, 10);
            when 1 | 2 | 10 => return to_unsigned(256, 10);
            when others     => return to_unsigned(0, 10);
        end case;
    end function;
    function f_vsh(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8                        => return to_unsigned(3, 3);
            when 4 | 12 | 1 | 2 | 10 | 5 | 6 | 14 => return to_unsigned(4, 3);
            when others                       => return to_unsigned(5, 3);
        end case;
    end function;
    function f_xs(t : std_logic_vector(3 downto 0)) return unsigned is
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
    -- class-distance bits per level
    function f_b(k : integer) return integer is
    begin
        if k < 2 then return 11; elsif k < 5 then return 10; else return 9; end if;
    end function;
    function f_c12(v : unsigned) return unsigned is
        variable w : unsigned(v'length - 1 downto 0);
    begin
        w := v;
        if w > 4095 then return to_unsigned(4095, 12); else return w(11 downto 0); end if;
    end function;

    -- per-mode control words: bases (bit k = level k + 1 is base 3), masks (4 bits per level), anchor codes
    -- (2 bits per axis: 0, 1/3, 2/3, 1/2), zoom bias (Q8, as a positive number subtracted)
    type t_u8 is array (0 to 7) of unsigned(7 downto 0);
    type t_u32 is array (0 to 7) of unsigned(31 downto 0);
    type t_u6 is array (0 to 7) of unsigned(5 downto 0);
    type t_u9 is array (0 to 7) of unsigned(8 downto 0);
    constant K_BASES : t_u8 := (x"FF", x"00", x"00", x"FF", x"FF", x"FF", x"FF", x"55");
    constant K_MASKS : t_u32 := (x"CCCCCCCC", x"AAAAAAAA", x"99999999", x"DDDDDDDD",
                                 x"EEEEEEEE", x"99999999", x"33333333", x"ACACACAC");
    constant K_ANCH : t_u6 := ("000000", "010100", "011000", "000011", "000000", "000011", "001111", "000000");
    constant K_BIAS : t_u9 := (to_unsigned(0, 9), to_unsigned(406, 9), to_unsigned(0, 9), to_unsigned(406, 9),
                               to_unsigned(406, 9), to_unsigned(203, 9), to_unsigned(406, 9), to_unsigned(0, 9));
    -- anchor in sixths of the period: 0, 1/3, 2/3, 1/2
    function f_a6(c : unsigned(1 downto 0)) return unsigned is
    begin
        case c is
            when "01"   => return to_unsigned(2, 3);
            when "10"   => return to_unsigned(4, 3);
            when "11"   => return to_unsigned(3, 3);
            when others => return to_unsigned(0, 3);
        end case;
    end function;
    -- camera cell store: one 12-bit vertical-slew state per 8-pixel cell
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check : boolean;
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
    signal s_h1, s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_la    : unsigned(12 downto 0) := (others => '0');
    signal s_ld    : signed(15 downto 0) := (others => '0');
    signal s_lm, s_lp1, s_lp2 : unsigned(21 downto 0) := (others => '0');
    signal s_lmag  : unsigned(15 downto 0) := (others => '0');
    signal s_lneg, s_ln1, s_ln2 : std_logic := '0';
    signal s_lsum  : signed(16 downto 0) := (others => '0');
    signal s_e12   : signed(11 downto 0) := (others => '0');
    signal s_cfirst, s_cf1 : std_logic := '0';
    signal s_csum  : unsigned(25 downto 0) := (others => '0');

    -- ROMs
    signal r_pal_a : unsigned(9 downto 0) := (others => '0');
    signal r_pal_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_sin_a, r_exp_a : unsigned(7 downto 0) := (others => '0');
    signal r_sin_q, r_exp_q : unsigned(15 downto 0) := (others => '0');

    -- output filter stores (as the shell)
    type t_dl is array (0 to 15) of std_logic_vector(31 downto 0);
    signal da : t_dl := (others => (others => '0'));
    attribute no_rw_check of da : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_fa : std_logic_vector(31 downto 0) := (others => '0');
    type t_vy is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_vc is array (0 to 511) of std_logic_vector(15 downto 0);
    signal vy : t_vy := (others => x"10");
    signal vc : t_vc := (others => x"8080");
    attribute no_rw_check of vy : signal is true;
    attribute no_rw_check of vc : signal is true;
    signal v_k29, v_k31 : unsigned(10 downto 0) := (others => '0');
    signal v_qy, v_fy, v_wyd : std_logic_vector(7 downto 0) := x"10";
    signal v_qc, v_fc, v_wcd : std_logic_vector(15 downto 0) := x"8080";
    signal v_wya : unsigned(9 downto 0) := (others => '0');
    signal v_wca : unsigned(8 downto 0) := (others => '0');
    signal v_wye, v_wce : std_logic := '0';
    signal v_py, v_pu, v_pv : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- oscillator source (Source = Osc): 2-D triangle lattice, 640 x 540 virtual px, drifting
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(12 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), switches (latched per field), mode (raw K1, hysteresis)
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(307 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(870 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(205 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(716 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal c_s7, c_s8, c_s9, c_s10, c_osc : std_logic := '0';
    signal c_md  : unsigned(2 downto 0) := (others => '0');
    signal c_sd  : std_logic := '0';
    signal z_first : std_logic := '0';
    signal z_vsh : unsigned(2 downto 0) := to_unsigned(5, 3);

    -- per-mode words (from c_md)
    signal c_bases : unsigned(7 downto 0) := x"FF";
    signal c_masks : unsigned(31 downto 0) := x"CCCCCCCC";
    signal c_anch  : unsigned(5 downto 0) := (others => '0');
    signal c_bias  : unsigned(8 downto 0) := (others => '0');

    -- LFO phases
    signal z_psl, z_ptl, z_pph : unsigned(15 downto 0) := (others => '0');

    -- field engine
    type t_rf is array (0 to 63) of signed(31 downto 0);
    function f_rfinit return t_rf is
        variable v : t_rf;
    begin
        for i in 0 to 63 loop v(i) := signed(C_TG_RF(i)); end loop;
        return v;
    end function;
    signal rf : t_rf := f_rfinit;
    attribute no_rw_check of rf : signal is true;
    signal u_rfa, u_rfwa : unsigned(5 downto 0) := (others => '0');
    signal u_rfq, u_rfwd : signed(31 downto 0) := (others => '0');
    signal u_rfwe : std_logic := '0';
    signal u_pc   : unsigned(8 downto 0) := (others => '0');
    signal u_rom_q : std_logic_vector(15 downto 0) := (others => '0');
    signal u_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal u_st   : integer range 0 to 10 := 0;
    signal u_sum  : signed(32 downto 0) := (others => '0');
    signal u_madd : signed(31 downto 0) := (others => '0');
    signal u_mph  : std_logic := '0';
    signal u_bq   : signed(31 downto 0) := (others => '0');
    signal u_frev, u_fadd : std_logic := '0';
    signal u_run, u_done : std_logic := '0';
    signal u_acc, u_ctl, u_prh : signed(31 downto 0) := (others => '0');
    signal u_prl, u_mb : unsigned(17 downto 0) := (others => '0');
    signal u_cnt  : unsigned(5 downto 0) := (others => '0');
    signal z_l0   : signed(13 downto 0) := (others => '0');
    signal z_dd0  : signed(7 downto 0) := (others => '0');
    -- level loop
    signal y_run  : std_logic := '0';
    signal y_cnt  : unsigned(5 downto 0) := (others => '0');
    signal y_d1, y_d2 : signed(13 downto 0) := (others => '0');
    signal y_l    : signed(13 downto 0) := (others => '0');
    signal y_dd   : signed(8 downto 0) := (others => '0');
    signal y_dc, y_an : unsigned(2 downto 0) := (others => '0');
    signal y_anl  : unsigned(1 downto 0) := (others => '0');

    -- per-field results
    type t_s26 is array (0 to 2) of signed(25 downto 0);
    type t_u30 is array (0 to 2) of unsigned(29 downto 0);
    signal c_du, c_dv : t_s26 := (others => (others => '0'));
    signal c_o  : t_u30 := (others => (others => '0'));
    type t_a3 is array (0 to 7) of unsigned(2 downto 0);
    type t_a2 is array (0 to 7) of unsigned(1 downto 0);
    signal c_ta : t_a3 := (others => (others => '0'));
    signal c_tae : t_a2 := (others => (others => '0'));
    signal c_e12f : signed(11 downto 0) := (others => '0');
    signal c_meank : unsigned(13 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- DDAs
    signal l_p, b_p : t_u30 := (others => (others => '0'));

    -- engine (level k = 0 .. 7; array index k)
    type t_h3 is array (0 to 2) of unsigned(17 downto 0);
    type t_e3 is array (0 to 2) of unsigned(19 downto 0);
    type t_es is array (0 to 7) of t_e3;                  -- es(level)(axis): one driver per level process
    signal eh : t_h3 := (others => (others => '0'));
    signal es : t_es := (others => (others => (others => '0')));
    type t_b8 is array (0 to 7) of std_logic_vector(2 downto 0);
    signal ecl : t_b8 := (others => (others => '0'));
    type t_ep is array (0 to 8) of signed(11 downto 0);
    signal ep : t_ep := (others => (others => '0'));
    type t_st4 is array (0 to 8) of unsigned(3 downto 0);
    type t_st1 is array (0 to 8) of std_logic;
    signal st_r, st_r2 : t_st4 := (others => x"F");

    -- end stages
    type t_lr is array (0 to 2047) of std_logic_vector(3 downto 0);
    signal lr : t_lr := (others => x"F");
    attribute no_rw_check of lr : signal is true;
    signal lr_ra, lr_a1, lr_wa : unsigned(10 downto 0) := (others => '0');
    signal lr_q, lr_wd, lr2_q, lr2_wd : std_logic_vector(3 downto 0) := x"F";
    signal lr2 : t_lr := (others => x"F");
    attribute no_rw_check of lr2 : signal is true;
    signal p14_ruu : unsigned(3 downto 0) := x"F";
    signal f_sec : std_logic := '0';
    signal lr_we : std_logic := '0';
    signal p13_r, p14_r, p14_rl, p14_rll, p14_ru : unsigned(3 downto 0) := x"F";
    signal p13_a, p14_a, p15_a : unsigned(2 downto 0) := (others => '0');
    signal p13_g, p14_g, p15_g, p14_dx, p15_dx, p15_ef, p15_sh, f_first, f_ly : std_logic := '0';
    signal p15_m1, p15_m2, p15_m3, p16_m, p16_m3 : unsigned(3 downto 0) := x"F";
    signal p15_ed, p16_ed, p16_ef, p16_sh, p16_g, p16_dx, p17_ef, p17_sh, p17_g, p17_dx : std_logic := '0';
    signal p16_a, p17_a : unsigned(2 downto 0) := (others => '0');
    signal p17_ae, p17_e2 : unsigned(1 downto 0) := (others => '0');
    signal p15_r3, p16_r3, p17_r3 : unsigned(2 downto 0) := (others => '0');
    signal p15_run : unsigned(4 downto 0) := (others => '0');
    signal c_shw  : unsigned(4 downto 0) := to_unsigned(24, 5);
    signal c_wl2, c_wr2 : std_logic := '1';
    signal s_y46, s_u46, s_v46 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    type t_yq is array (0 to 5) of unsigned(9 downto 0);
    signal s_yq : t_yq := (others => to_unsigned(64, 10));
    signal s_y48, s_u48, s_v48 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y51, s_u51, s_v51 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y52, s_u52, s_v52 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y53 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u53, s_v53 : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_KY : unsigned(9 downto 0) := unsigned(C_TG_K(31 downto 22));
    constant C_KU : unsigned(9 downto 0) := unsigned(C_TG_K(21 downto 12));
    constant C_KV : unsigned(9 downto 0) := unsigned(C_TG_K(11 downto 2));

    -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr   : t_bit_shift := (others => '0');
    -- hsync / vsync / field delayed C_LAT clocks through a block-RAM ring (write at y_wp, read y_wp - (C_LAT - 2))
    type t_yr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal yr : t_yr := (others => "1111");
    attribute no_rw_check of yr : signal is true;
    signal y_wp, y_rp : unsigned(7 downto 0) := (others => '0');
    signal y_q  : std_logic_vector(3 downto 0) := "1111";

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_yr : process(clk)
    begin
        if rising_edge(clk) then
            y_q <= yr(to_integer(y_rp));
            yr(to_integer(y_wp)) <= '0' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            y_wp <= y_wp + 1;
            y_rp <= y_wp - (C_LAT - 2);
        end if;
    end process p_yr;

    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            r_pal_q <= C_TG_PAL(to_integer(r_pal_a));
        end if;
    end process p_pal;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_sin_q <= unsigned(C_TG_SIN(to_integer(r_sin_a)));
            r_exp_q <= unsigned(C_TG_EXP(to_integer(r_exp_a)));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, glide, mode
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k1 : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_xsr <= f_xs(s_tid);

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
                c_s7  <= registers_in(6)(0);
                c_s8  <= registers_in(6)(1);
                c_s9  <= registers_in(6)(2);
                c_s10 <= registers_in(6)(3);
                c_osc <= registers_in(6)(4);
                -- K1: eight equal zones, a new zone latches only 8 counts inside it (not at the two ends)
                v_k1 := unsigned(registers_in(0));
                if (v_k1(6 downto 3) /= "0000" and v_k1(6 downto 3) /= "1111") or
                   (v_k1(9 downto 7) = "000" and v_k1(6 downto 3) = "0000") or
                   (v_k1(9 downto 7) = "111" and v_k1(6 downto 3) = "1111") then
                    c_md <= v_k1(9 downto 7);
                end if;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
                z_psl <= z_psl + 47;
                z_ptl <= z_ptl + 64;
                z_pph <= z_pph + 35;
                if s_xsr = 4 then c_sd <= '1'; else c_sd <= '0'; end if;
                -- line width in pixels: 4 at 1080, 3 at 720p, 2 at SD (about 4 virtual px everywhere)
                if s_xsr = 4 then c_wl2 <= '0'; else c_wl2 <= '1'; end if;
                if s_xsr = 2 then c_wr2 <= '1'; else c_wr2 <= '0'; end if;
                case to_integer(s_xsr) is
                    when 4      => c_shw <= to_unsigned(12, 5);
                    when 3      => c_shw <= to_unsigned(16, 5);
                    when others => c_shw <= to_unsigned(24, 5);
                end case;
                z_vsh <= f_vsh(s_tid);
                z_first <= '1';
            elsif g_start = '1' then
                z_first <= '0';
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);
            c_bases <= K_BASES(to_integer(c_md));
            c_masks <= K_MASKS(to_integer(c_md));
            c_anch  <= K_ANCH(to_integer(c_md));
            c_bias  <= K_BIAS(to_integer(c_md));

            -- shared glide (1/8 of the gap per field, +-2 deadband; +-4 on the camera channel): four clocks per
            -- channel, run from the zone start by its own phase / channel counters (channel 0 unused)
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "001"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 1      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= s_g3; s_gr <= unsigned(registers_in(2));
                            when 3      => s_gm <= s_g4; s_gr <= unsigned(registers_in(3));
                            when 4      => s_gm <= s_g5; s_gr <= unsigned(registers_in(4));
                            when 5      => s_gm <= s_g6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= s_gp; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 32 or s_gd < -32 or (z_gc /= 5 and (s_gd > 16 or s_gd < -16)) then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        case to_integer(z_gc) is
                            when 1      => s_g2 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 2      => s_g3 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 3      => s_g4 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 4      => s_g5 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 5      => s_g6 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when others => s_gp <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                        end case;
                        z_gp <= "00";
                        if z_gc = 6 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Field engine (vblank zone): a 16-bit accumulator machine (tomogram.py: ISA, assembler, program, emulator).
    -- Started at zc = 64 of every zone from PC 0 (straight-line program, ~3,800 clocks); five clocks per
    -- instruction (fetch, ROM, decode / RF address, RF read, execute) plus the serial units: shifts (1 bit a
    -- clock), the multiplier (18 steps, right-shifting, A = ACC signed, B = 18 unsigned bits), MRD (PR >> k a bit
    -- a clock), the sine / exp2 ROMs.  OUT writes the per-field port registers; END starts the level loop.
    ---------------------------------------------------------------------------
    p_prog : process(clk)
    begin
        if rising_edge(clk) then
            u_rom_q <= C_TG_PROG(to_integer(u_pc));
        end if;
    end process p_prog;

    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            u_rfq <= rf(to_integer(u_rfa));
            if u_rfwe = '1' then rf(to_integer(u_rfwa)) <= u_rfwd; end if;
        end if;
    end process p_rf;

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
            u_rfwe <= '0';
            u_done <= '0';
            if s_zone = '1' and s_zc = 64 then
                u_run <= '1'; u_pc <= (others => '0'); u_st <= 0;
            elsif u_run = '1' then
                v_op := to_integer(unsigned(u_ir(15 downto 11)));
                v_n  := to_integer(unsigned(u_ir(10 downto 5)));
                v_k  := unsigned(u_ir(4 downto 0));
                v_imm := resize(signed(u_ir(10 downto 0)), 32);
                case u_st is
                    when 0 => u_st <= 2;                                   -- u_pc -> the program ROM's registered word
                    when 2 => u_ir <= u_rom_q; u_rfa <= unsigned(u_rom_q(10 downto 5)); u_st <= 3;
                    when 3 =>                                              -- RF read; the control input
                        case v_n is
                            when 0  => u_ctl <= signed(resize(s_g2, 32));
                            when 1  => u_ctl <= signed(resize(s_g3, 32));
                            when 2  => u_ctl <= signed(resize(s_g4, 32));
                            when 3  => u_ctl <= signed(resize(s_g5, 32));
                            when 4  => u_ctl <= signed(resize(s_g6, 32));
                            when 5  => u_ctl <= signed(resize(s_gp, 32));
                            when 6  => u_ctl <= signed(resize(z_psl, 32));
                            when 7  => u_ctl <= signed(resize(z_ptl, 32));
                            when 8  => u_ctl <= signed(resize(z_pph, 32));
                            when 9  => u_ctl <= signed(resize(s_xsr, 32));
                            when 10 => u_ctl <= signed(resize(f_ys(s_tid), 32));
                            when 11 => u_ctl <= signed(resize(f_rc(s_tid), 32));
                            when 12 => u_ctl <= (0 => c_sd, others => '0');
                            when 13 => u_ctl <= signed(resize(s_csum, 32));
                            when 14 => u_ctl <= signed(resize(c_bias, 32));
                            when 15 => u_ctl <= signed(resize(f_lm(s_tid), 32));
                            when 16 => u_ctl <= signed(resize(f_a6(c_anch(5 downto 4)), 32));
                            when 17 => u_ctl <= signed(resize(f_a6(c_anch(3 downto 2)), 32));
                            when 18 => u_ctl <= signed(resize(f_a6(c_anch(1 downto 0)), 32));
                            when others => u_ctl <= (others => '0');
                        end case;
                        u_st <= 4;
                    when 4 =>                                              -- operand B (immediate or register), flags
                        if v_op = 20 or v_op = 21 or v_op = 22 or v_op = 23 then u_bq <= v_imm; else u_bq <= u_rfq; end if;
                        if v_op = 5 or v_op = 21 then u_frev <= '1'; else u_frev <= '0'; end if;
                        if v_op = 3 or v_op = 20 then u_fadd <= '1'; else u_fadd <= '0'; end if;
                        u_st <= 9;
                    when 9 =>                                              -- the ALU sum, registered
                        if u_frev = '1' then                               -- RSB: B - ACC
                            v_x := resize(u_bq, 33); v_y := resize(u_acc, 33);
                        else
                            v_x := resize(u_acc, 33); v_y := resize(u_bq, 33);
                        end if;
                        if u_fadd = '1' then u_sum <= v_x + v_y; else u_sum <= v_x - v_y; end if;
                        u_st <= 10;
                    when 10 =>                                             -- execute
                        u_pc <= u_pc + 1;
                        u_st <= 0;
                        v_b := u_bq;
                        v_t := u_sum;
                        v_lt := u_sum(32);                                 -- ACC < B (for MIN / MAX)
                        case v_op is
                            when 1  => u_acc <= u_rfq;
                            when 2  => u_rfwe <= '1'; u_rfwa <= to_unsigned(v_n, 6); u_rfwd <= u_acc;
                            when 3 | 4 | 5 | 20 | 21 => u_acc <= v_t(31 downto 0);
                            when 6 | 22 => if v_lt = '0' then u_acc <= v_b; end if;
                            when 7 | 23 => if v_lt = '1' then u_acc <= v_b; end if;
                            when 8  => u_acc <= v_imm;
                            when 9  => u_acc <= u_acc and signed(resize(unsigned(u_ir(10 downto 0)), 32));
                            when 10 | 11 => u_cnt <= resize(v_k, 6); u_st <= 5;
                            when 12 => u_cnt <= resize(unsigned(u_rfq(4 downto 0)), 6); u_st <= 5;
                            when 13 | 24 =>
                                u_prh <= (others => '0'); u_prl <= (others => '0'); u_cnt <= to_unsigned(18, 6); u_st <= 6; u_mph <= '0';
                                if v_op = 24 then u_mb <= resize(unsigned(u_ir(10 downto 0)), 18);
                                else u_mb <= unsigned(u_rfq(17 downto 0)); end if;
                            when 14 => u_cnt <= resize(v_k, 6); u_st <= 7;
                            when 15 => r_sin_a <= unsigned(u_acc(7 downto 0)); u_cnt <= to_unsigned(2, 6); u_st <= 8;
                            when 16 => r_exp_a <= unsigned(u_acc(7 downto 0)); u_cnt <= to_unsigned(2, 6); u_st <= 8;
                            when 17 => u_acc <= u_ctl;
                            when 18 =>
                                case v_n is
                                    when 0 | 1 | 2 => c_du(v_n) <= u_acc(25 downto 0);
                                    when 3 | 4 | 5 => c_dv(v_n - 3) <= u_acc(25 downto 0);
                                    when 6 | 7 | 8 => c_o(v_n - 6) <= unsigned(u_acc(29 downto 0));
                                    when 12 => c_e12f <= u_acc(11 downto 0);
                                    when 13 => c_meank <= unsigned(u_acc(13 downto 0));
                                    when 16 => z_l0 <= u_acc(13 downto 0);
                                    when 17 => z_dd0 <= u_acc(7 downto 0);
                                    when others => null;
                                end case;
                            when 19 => u_run <= '0'; u_done <= '1';
                            when others => null;
                        end case;
                    when 5 =>                                              -- shifts
                        if u_cnt = 0 then
                            u_st <= 0;
                        else
                            u_cnt <= u_cnt - 1;
                            if v_op = 10 then u_acc <= shift_left(u_acc, 1); else u_acc <= shift_right(u_acc, 1); end if;
                        end if;
                    when 6 =>                                              -- multiply steps
                        if u_cnt = 0 then
                            u_st <= 0;
                        else
                            -- two clocks a step: the addend registered, then the add and shift
                            if u_mph = '0' then
                                if u_mb(0) = '1' then u_madd <= u_acc; else u_madd <= (others => '0'); end if;
                                u_mph <= '1';
                            else
                                u_cnt <= u_cnt - 1;
                                v_t := resize(u_prh, 33) + resize(u_madd, 33);
                                u_prh <= v_t(32 downto 1);
                                u_prl <= v_t(0) & u_prl(17 downto 1);
                                u_mb <= '0' & u_mb(17 downto 1);
                                u_mph <= '0';
                            end if;
                        end if;
                    when 7 =>                                              -- MRD: PR >> k, then ACC = the low 32 bits
                        if u_cnt = 0 then
                            u_acc <= u_prh(13 downto 0) & signed(u_prl);
                            u_st <= 0;
                        else
                            u_cnt <= u_cnt - 1;
                            u_prh <= u_prh(31) & u_prh(31 downto 1);
                            u_prl <= u_prh(0) & u_prl(17 downto 1);
                        end if;
                    when others =>                                         -- sine / exp2 ROM
                        if u_cnt = 0 then
                            if v_op = 15 then u_acc <= signed(resize(r_sin_q, 32)); else u_acc <= signed(resize(r_exp_q, 32)); end if;
                            u_st <= 0;
                        else
                            u_cnt <= u_cnt - 1;
                        end if;
                end case;
            end if;
        end if;
    end process p_cpu;

    ---------------------------------------------------------------------------
    -- Level loop (after END, 8 levels x 8 clocks): log2 of the level's pixel size L += 406 (base 3) / 256
    -- (base 2); alpha = min(Nyquist ramp (5806 - L) / 64, depth clamp(dd)), line alpha = min((5330 - L) / 128,
    -- depth / 3); dd -= 12 per level
    ---------------------------------------------------------------------------
    p_lvl : process(clk)
        variable v_lv : integer range 0 to 7;
        variable v_an : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            if u_done = '1' then
                y_run <= '1'; y_cnt <= (others => '0');
                y_l <= z_l0; y_dd <= resize(z_dd0, 9);
            elsif y_run = '1' then
                y_cnt <= y_cnt + 1;
                if y_cnt = 63 then y_run <= '0'; end if;
                v_lv := to_integer(y_cnt(5 downto 3));
                case to_integer(y_cnt(2 downto 0)) is
                    when 0 =>
                        if c_bases(v_lv) = '1' then y_l <= y_l + 406; else y_l <= y_l + 256; end if;
                    when 1 =>
                        if y_dd < 0 then y_dc <= (others => '0'); elsif y_dd > 6 then y_dc <= to_unsigned(6, 3); else y_dc <= unsigned(y_dd(2 downto 0)); end if;
                        y_d1 <= to_signed(5806, 14) - y_l;
                        y_d2 <= to_signed(5330, 14) - y_l;
                    when 2 =>
                        v_an := shift_right(y_d1, 6);
                        if v_an < 0 then y_an <= (others => '0'); elsif v_an > 6 then y_an <= to_unsigned(6, 3); else y_an <= unsigned(v_an(2 downto 0)); end if;
                        v_an := shift_right(y_d2, 7);
                        if v_an < 0 then y_anl <= (others => '0'); elsif v_an > 2 then y_anl <= to_unsigned(2, 2); else y_anl <= unsigned(v_an(1 downto 0)); end if;
                    when 3 =>
                        if y_dc < y_an then c_ta(v_lv) <= y_dc; else c_ta(v_lv) <= y_an; end if;
                        if y_dc >= 6 then c_tae(v_lv) <= y_anl;
                        elsif y_dc >= 3 and y_anl /= 0 then c_tae(v_lv) <= "01";
                        else c_tae(v_lv) <= "00"; end if;
                    when 4 =>
                        y_dd <= y_dd - 12;
                    when others => null;
                end case;
            end if;
        end if;
    end process p_lvl;

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start 3/4 clocks after the source's avid rise, field-latched width)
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
    -- Source side: oscillator (2-D triangle lattice, drifting) or camera luma ((Y >> 2) - 16), averaged over
    -- 8-pixel cells, each cell slewed down the screen (one pole per line, 1/8 .. 1/32 by mode; the first line of
    -- a field loads directly; the state lives in the cell store), then slewed across by two one-pole filters
    -- (1/16 per pixel), times K6 (Osc 2x).  The per-pixel cut: eps = eps_field + (meanK - lumK) x 53 / 64.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(12 downto 0);
        variable v_k : signed(15 downto 0);
        variable v_m : signed(22 downto 0);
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

            -- 1: sample
            if c_osc = '1' then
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
            if s_zone = '1' then s_cfirst <= '1';
            elsif s_lav = '1' and data_in.avid = '0' then s_cfirst <= '0'; end if;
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
            s_cf1 <= s_cfirst;
            -- 3: state += (cell average x 16 - state) >> vsh  (the first line of the field loads)
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            case to_integer(z_vsh) is
                when 3      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 3);
                when 4      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 4);
                when others => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 5);
            end case;
            if s_cf1 = '1' then s_new <= s_sum8 & '0'; else s_new <= unsigned(v_d(11 downto 0)); end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write; the field sum of the cell states (8-bit) for the mean
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);
            if u_done = '1' then
                s_csum <= (others => '0');
            elsif s_f2 = '1' then
                s_csum <= s_csum + resize(s_new(11 downto 4), 26);
            end if;

            -- pixel side: the cell stream (the line above's state; on the first line the latest cell sum), two
            -- slews across, x K6, then the per-pixel cut
            if s_cfirst = '1' then s_lv <= s_sum8 & '0'; else s_lv <= unsigned(s_lb_q(11 downto 0)); end if;
            v_e  := signed(resize(s_lv, 13)) - signed(resize(s_h1, 13));
            v_e  := signed(resize(s_h1, 13)) + shift_right(v_e, 4);
            s_h1 <= unsigned(v_e(11 downto 0));
            v_e  := signed(resize(s_h1, 13)) - signed(resize(s_h2, 13));
            v_e  := signed(resize(s_h2, 13)) + shift_right(v_e, 4);
            s_h2 <= unsigned(v_e(11 downto 0));
            s_la <= s_h2(11 downto 4) * s_g6(12 downto 8);                              -- luma x K6 (5 bits)
            if c_osc = '1' then
                s_ld <= signed(resize(c_meank & '0', 16)) - signed(resize(s_la & '0', 16));
            else
                s_ld <= signed(resize(c_meank, 16)) - signed(resize(s_la, 16));
            end if;
            -- x 53 on the magnitude (no sum of two copies of a sign-extended value: the router1 self-add trap):
            -- |d| x ((64 - 8) - (2 + 1)) as two partial terms, their difference, >> 6, then the sign
            if s_ld(15) = '1' then s_lmag <= unsigned(-s_ld); else s_lmag <= unsigned(s_ld); end if;
            s_lneg <= s_ld(15);
            s_lp1 <= shift_left(resize(s_lmag, 22), 6) - shift_left(resize(s_lmag, 22), 3);
            s_lp2 <= shift_left(resize(s_lmag, 22), 1) + resize(s_lmag, 22);
            s_ln1 <= s_lneg;
            s_lm <= s_lp1 - s_lp2;
            s_ln2 <= s_ln1;
            if s_ln2 = '1' then
                s_lsum <= resize(c_e12f, 17) - signed(resize(s_lm(21 downto 6), 17));
            else
                s_lsum <= resize(c_e12f, 17) + signed(resize(s_lm(21 downto 6), 17));
            end if;
            if s_lsum > 2047 then s_e12 <= to_signed(2047, 12);
            elsif s_lsum < -2047 then s_e12 <= to_signed(-2047, 12);
            else s_e12 <= s_lsum(11 downto 0); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- DDAs: the line starts (loaded in the zone, latched at each line start, then advanced) and the beam
    -- (stage 1 = the position of the pixel)
    ---------------------------------------------------------------------------
    p_dda : process(clk)
    begin
        if rising_edge(clk) then
            for i in 0 to 2 loop
                if u_done = '1' then
                    l_p(i) <= c_o(i);
                elsif g_start = '1' then
                    b_p(i) <= l_p(i);
                    l_p(i) <= l_p(i) + unsigned(resize(c_dv(i), 30));
                elsif g_avid = '1' then
                    b_p(i) <= b_p(i) + unsigned(resize(c_du(i), 30));
                end if;
            end loop;
        end if;
    end process p_dda;

    ---------------------------------------------------------------------------
    -- The engine (stage 2 = the beam position registered): level k (0 .. 7) at stages k + 3 (s), k + 4 (u),
    -- k + 5 (class / compares), k + 6 (state)
    ---------------------------------------------------------------------------
    p_ein : process(clk)
    begin
        if rising_edge(clk) then
            for i in 0 to 2 loop
                eh(i) <= b_p(i)(29 downto 12);
            end loop;
            ep(0) <= s_e12;
            for k in 1 to 8 loop ep(k) <= ep(k - 1); end loop;
            st_r(0) <= x"F"; st_r2(0) <= x"F";
        end if;
    end process p_ein;

    g_lvl : for k in 0 to 7 generate
        constant WI : integer := 18 - k;
        constant BK : integer := f_b(k);
    begin
        p_eng : process(clk)
            variable v_s   : unsigned(WI + 1 downto 0);
            variable v_d   : unsigned(1 downto 0);
            variable v_fb  : unsigned(BK - 1 downto 0);
            variable v_mag : unsigned(BK - 1 downto 0);
            variable v_t   : signed(BK + 1 downto 0);
            variable v_u   : signed(BK + 1 downto 0);
            variable v_c   : integer range 0 to 3;
            variable v_m   : unsigned(3 downto 0);
            variable v_e   : signed(11 downto 0);
            variable v_h   : unsigned(WI - 1 downto 0);
        begin
            if rising_edge(clk) then
                v_m := c_masks(4 * k + 3 downto 4 * k);
                for i in 0 to 2 loop
                    -- A: s = 2h + (base 3 ? h : 0); h = the previous level's s (low bits) >> 1, or the beam
                    if k = 0 then v_h := eh(i)(WI - 1 downto 0); else v_h := es(k - 1)(i)(WI downto 1); end if;
                    if c_bases(k) = '1' then
                        es(k)(i) <= resize(shift_left(resize(v_h, WI + 2), 1) + resize(v_h, WI + 2), 20);
                    else
                        es(k)(i) <= resize(shift_left(resize(v_h, WI + 2), 1), 20);
                    end if;
                    -- B: the class: u = t + eps >= 0 (t = the signed distance into the class region, BK bits)
                    v_s  := es(k)(i)(WI + 1 downto 0);
                    v_d  := v_s(WI + 1 downto WI);
                    v_fb := v_s(WI - 1 downto WI - BK);
                    if c_bases(k) = '1' and v_d = "01" then
                        if v_fb(BK - 1) = '1' then v_mag := not v_fb; else v_mag := v_fb; end if;
                    elsif v_d = "10" then
                        v_mag := not v_fb;
                    else
                        v_mag := v_fb;
                    end if;
                    if v_d = "01" then
                        v_t := signed(resize(v_mag, BK + 2));
                    else
                        v_t := signed(resize(v_mag, BK + 2)) - to_signed(2 ** BK, BK + 2);
                    end if;
                    v_e := shift_right(ep(k), 12 - BK);
                    v_u := v_t + resize(v_e, BK + 2);
                    ecl(k)(i) <= not v_u(BK + 1);
                end loop;
                -- D: removal; the state (first removal level r, the ghost's next level r2)
                v_c := 0;
                for i in 0 to 2 loop
                    if ecl(k)(i) = '1' then v_c := v_c + 1; end if;
                end loop;
                st_r(k + 1) <= st_r(k); st_r2(k + 1) <= st_r2(k);
                if v_m(v_c) = '1' then
                    if st_r(k) = 15 then
                        st_r(k + 1) <= to_unsigned(k + 1, 4);
                    elsif st_r2(k) = 15 then
                        st_r2(k + 1) <= to_unsigned(k + 1, 4);
                    end if;
                end if;
            end if;
        end process p_eng;
    end generate g_lvl;

    ---------------------------------------------------------------------------
    -- Screen-space edges and the palette.  The state of level 8 is stage 12.  13: alpha / ghost lookups, the
    -- r line store read (the line above, issued at 12); 14: neighbours (left 1, left 2, above); 15: edge (r
    -- differs from a neighbour; its level = the coarser of the two), emboss (the upper / left neighbour is
    -- higher: shadow side), the inner-shadow run (pixels since entering a hole from higher ground on the left);
    -- 16 palette address; 17 ROM; 18 black off the generated avid
    ---------------------------------------------------------------------------
    p_lr : process(clk)
    begin
        if rising_edge(clk) then
            lr_q <= lr(to_integer(lr_ra));
            if lr_we = '1' then lr(to_integer(lr_wa)) <= lr_wd; end if;
        end if;
    end process p_lr;

    -- the line above's "line above": r two lines up (written with the first store's read data, same address)
    p_lr2 : process(clk)
    begin
        if rising_edge(clk) then
            lr2_q <= lr2(to_integer(lr_ra));
            if lr_we = '1' then lr2(to_integer(lr_wa)) <= lr2_wd; end if;
        end if;
    end process p_lr2;

    p_end : process(clk)
        variable v_r, v_r2 : integer range 0 to 15;
        variable v_th : std_logic_vector(1 downto 0);
        variable v_lon, v_g, v_sb, v_on : std_logic;
        variable v_e, v_l, v_ll, v_rr, v_rr2, v_u : unsigned(3 downto 0);
        variable v_ed, v_dk : std_logic;
    begin
        if rising_edge(clk) then
            -- r store addresses: read the column of the stage-12 pixel, write the stage-14 pixel's (2 behind)
            if s_gav_sr(10) = '1' then lr_ra <= lr_ra + 1; else lr_ra <= (others => '0'); end if;
            lr_a1 <= lr_ra; lr_wa <= lr_a1;
            lr_we <= s_gav_sr(11); lr_wd <= std_logic_vector(p13_r); lr2_wd <= lr_q;
            -- 13
            v_r := to_integer(st_r(8)); v_r2 := to_integer(st_r2(8));
            p13_r <= st_r(8);
            if v_r = 15 then p13_a <= (others => '0'); else p13_a <= c_ta(to_integer(st_r(8)(2 downto 0) - 1)); end if;
            p13_g <= '0';
            if v_r /= 15 then
                if v_r2 = 15 then p13_g <= '1';
                elsif c_ta(to_integer(st_r2(8)(2 downto 0) - 1)) <= 3 then p13_g <= '1'; end if;
            end if;
            -- 14
            p14_r <= p13_r; p14_rl <= p14_r; p14_rll <= p14_rl;
            if f_first = '1' then p14_ru <= p13_r; else p14_ru <= unsigned(lr_q); end if;
            if f_first = '1' then p14_ruu <= p13_r; elsif f_sec = '1' then p14_ruu <= unsigned(lr_q); else p14_ruu <= unsigned(lr2_q); end if;
            p14_a <= p13_a; p14_g <= p13_g;
            if s_gav_sr(11) = '0' then p14_dx <= '0'; else p14_dx <= not p14_dx; end if;
            -- 15 .. 17: edge level = the minimum of r and its neighbours (a neighbour equal to r changes nothing), an
            -- edge where any neighbour differs; shadow side = a higher upper / left neighbour (a neighbour outside
            -- the line, or beyond the mode's line width, counts as the pixel itself); a min tree over three stages
            if s_gav_sr(13) = '1' then v_l := p14_rl; else v_l := p14_r; end if;
            if s_gav_sr(14) = '1' and c_wl2 = '1' then v_ll := p14_rll; else v_ll := v_l; end if;
            if s_gav_sr(11) = '1' then v_rr := p13_r; else v_rr := p14_r; end if;
            if s_gav_sr(10) = '1' and c_wr2 = '1' then v_rr2 := st_r(8); else v_rr2 := v_rr; end if;
            if v_l < v_ll then p15_m1 <= v_l; else p15_m1 <= v_ll; end if;
            if v_rr < v_rr2 then p15_m2 <= v_rr; else p15_m2 <= v_rr2; end if;
            if p14_ru < p14_ruu then v_u := p14_ru; else v_u := p14_ruu; end if;
            if v_u < p14_r then p15_m3 <= v_u; else p15_m3 <= p14_r; end if;
            if v_l /= p14_r or v_ll /= p14_r or v_rr /= p14_r or v_rr2 /= p14_r or p14_ru /= p14_r or p14_ruu /= p14_r then
                p15_ed <= '1'; else p15_ed <= '0'; end if;
            if v_l > p14_r or p14_ru > p14_r then p15_ef <= '1'; else p15_ef <= '0'; end if;
            -- inner shadow run: restarts where the scan enters a hole from higher ground
            if s_gav_sr(12) = '0' then
                p15_run <= (others => '1');
            elsif v_l > p14_r and p14_r /= 15 then
                p15_run <= (others => '0');
            elsif p15_run /= 31 then
                p15_run <= p15_run + 1;
            end if;
            if p14_r /= 15 and (v_l > p14_r or p15_run < c_shw) then p15_sh <= '1'; else p15_sh <= '0'; end if;
            p15_r3 <= resize(p14_r - 1, 3);
            p15_a <= p14_a; p15_g <= p14_g; p15_dx <= p14_dx;
            -- 16
            if p15_m1 < p15_m2 then p16_m <= p15_m1; else p16_m <= p15_m2; end if;
            p16_m3 <= p15_m3; p16_ed <= p15_ed; p16_ef <= p15_ef; p16_sh <= p15_sh; p16_r3 <= p15_r3;
            p16_a <= p15_a; p16_g <= p15_g; p16_dx <= p15_dx;
            -- 17
            if p16_m < p16_m3 then v_e := p16_m; else v_e := p16_m3; end if;
            if p16_ed = '1' and v_e /= 15 then p17_ae <= c_tae(to_integer(v_e(2 downto 0) - 1)); else p17_ae <= "00"; end if;
            if v_e >= 4 then p17_e2 <= "11"; else p17_e2 <= resize(v_e - 1, 2); end if;
            p17_ef <= p16_ef; p17_sh <= p16_sh; p17_r3 <= p16_r3; p17_a <= p16_a; p17_g <= p16_g; p17_dx <= p16_dx;
            -- 18: alpha by a 2 x 2 ordered dither (column, line parity; the output boxes and the vertical mix
            --     average it away exactly): the hole is drawn when alpha (sixths) >= 1 / 3 / 4 / 6
            v_th := p17_dx & f_ly;
            case v_th is
                when "00"   => if p17_a >= 1 then v_on := '1'; else v_on := '0'; end if;
                when "11"   => if p17_a >= 3 then v_on := '1'; else v_on := '0'; end if;
                when "01"   => if p17_a >= 4 then v_on := '1'; else v_on := '0'; end if;
                when others => if p17_a >= 6 then v_on := '1'; else v_on := '0'; end if;
            end case;
            if p17_ae = "10" or (p17_ae = "01" and p17_dx = f_ly) then v_lon := '1'; else v_lon := '0'; end if;
            v_g := p17_g and v_on;
            v_sb := v_on and c_s8 and p17_sh;
            if v_lon = '1' then
                r_pal_a <= c_s10 & c_s9 & c_s7 & c_s8 & '0' & p17_e2 & "01" & p17_ef;
            elsif v_on = '0' then
                r_pal_a <= c_s10 & c_s9 & c_s7 & c_s8 & "000000";
            else
                r_pal_a <= c_s10 & c_s9 & c_s7 & c_s8 & p17_r3 & '1' & v_g & v_sb;
            end if;
            -- 20: black off the generated avid (the ROM word, 19, registered in fabric here)
            if s_gav_sr(17) = '0' then
                s_y46 <= C_KY; s_u46 <= C_KU; s_v46 <= C_KV;
            else
                s_y46 <= unsigned(r_pal_q(31 downto 22)); s_u46 <= unsigned(r_pal_q(21 downto 12)); s_v46 <= unsigned(r_pal_q(11 downto 2));
            end if;
            s_bah <= s_bah(6 downto 0) & s_gav_sr(17);
            -- line parity (the first line of the field is 1); the first active line has no line above
            if s_zgo = '1' then f_ly <= '0'; elsif g_start = '1' then f_ly <= not f_ly; end if;
            if s_zgo = '1' then f_first <= '1'; f_sec <= '1';
            elsif s_gav_sr(13) = '1' and s_gav_sr(12) = '0' then f_first <= '0'; f_sec <= f_first; end if;
        end if;
    end process p_end;

    ---------------------------------------------------------------------------
    -- Output filter stores (as the shell)
    ---------------------------------------------------------------------------
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= da(to_integer(s_dr));
            da(to_integer(s_dp)) <= "000000000000" & std_logic_vector(s_u46) & std_logic_vector(s_v46);
            s_fa <= s_qa;                               -- = the chroma box input 8 pixels back
        end if;
    end process p_dl;

    p_vs : process(clk)
        variable v_s : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if s_gav_sr(19) = '1' then v_k29 <= v_k29 + 1; else v_k29 <= (others => '0'); end if;   -- column of the stage-21 pixel
            if s_gav_sr(21) = '1' then v_k31 <= v_k31 + 1; else v_k31 <= (others => '0'); end if;   -- column of the stage-23 pixel
            v_qy <= vy(to_integer(v_k29(10 downto 1)));
            v_qc <= vc(to_integer(v_k29(10 downto 2)));
            v_fy <= v_qy; v_fc <= v_qc;
            v_py <= s_y51; v_pu <= s_u51; v_pv <= s_v51;
            v_wye <= s_gav_sr(21) and v_k31(0);
            v_wya <= v_k31(10 downto 1);
            v_s := resize(s_y51, 11) + resize(v_py, 11); v_wyd <= std_logic_vector(v_s(10 downto 3));
            if s_gav_sr(21) = '1' and v_k31(1 downto 0) = "01" then v_wce <= '1'; else v_wce <= '0'; end if;
            v_wca <= v_k31(10 downto 2);
            v_s := resize(s_u51, 11) + resize(v_pu, 11); v_wcd(15 downto 8) <= std_logic_vector(v_s(10 downto 3));
            v_s := resize(s_v51, 11) + resize(v_pv, 11); v_wcd(7 downto 0) <= std_logic_vector(v_s(10 downto 3));
            if v_wye = '1' then vy(to_integer(v_wya)) <= v_wyd; end if;
            if v_wce = '1' then vc(to_integer(v_wca)) <= v_wcd; end if;
        end if;
    end process p_vs;

    ---------------------------------------------------------------------------
    -- Output conditioning (the HD HDMI bar fix, Tenbit relaxation 2026-11-26): luma [1 2 1]/4, chroma one
    -- [1 2 2 2 2 2 2 2 1]/16 box (a running sum with the per-line resync), the two aligned on the same centre;
    -- luma scaled toward black 13/16; a vertical [1 1]/2 with the line above (no single-row lines; it also
    -- cancels the line half of the 2 x 2 alpha dither, the horizontal filters the column half); the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_y  : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_mx : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- chroma box: stage 21 sums (snap back to the black once 8 blank samples are in), stage 22 output
            if s_bah = "00000000" then
                s_bau <= C_KU & "000"; s_bav <= C_KV & "000";
            else
                s_bau <= s_bau + s_u46 - unsigned(s_fa(19 downto 10));
                s_bav <= s_bav + s_v46 - unsigned(s_fa(9 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            -- luma: the stage-20 samples 3, 4 and 5 back (the box's centre)
            s_yq(0) <= s_y46;
            for i in 1 to 5 loop s_yq(i) <= s_yq(i - 1); end loop;
            if s_gav_sr(19) = '1' then
                v_y := resize(s_yq(3), 12) + shift_left(resize(s_yq(4), 12), 1) + resize(s_yq(5), 12);
                s_y48 <= v_y(11 downto 2);
                v_sc := resize(s_bau, 14) + s_baud; s_u48 <= v_sc(13 downto 4);
                v_sc := resize(s_bav, 14) + s_bavd; s_v48 <= v_sc(13 downto 4);
            else
                s_y48 <= C_KY; s_u48 <= C_KU; s_v48 <= C_KV;
            end if;
            -- 23: luma 13/16
            if s_y48 > 64 then v_dl := s_y48 - 64; else v_dl := (others => '0'); end if;
            s_y51 <= s_y48 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u51 <= s_u48; s_v51 <= s_v48;
            -- 24: vertical mix with the line above
            v_mx := resize(s_y51, 11) + resize(unsigned(v_fy) & "10", 11);             s_y52 <= v_mx(10 downto 1);
            v_mx := resize(s_u51, 11) + resize(unsigned(v_fc(15 downto 8)) & "10", 11); s_u52 <= v_mx(10 downto 1);
            v_mx := resize(s_v51, 11) + resize(unsigned(v_fc(7 downto 0)) & "10", 11);  s_v52 <= v_mx(10 downto 1);
            -- 25: blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y53 <= s_y52; s_u53 <= s_u52; s_v53 <= s_v52;
            else
                s_y53 <= to_unsigned(64, 10); s_u53 <= to_unsigned(512, 10); s_v53 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y53);
    data_out.u       <= std_logic_vector(s_u53);
    data_out.v       <= std_logic_vector(s_v53);
    data_out.hsync_n <= y_q(0);
    data_out.vsync_n <= y_q(1);
    data_out.field_n <= y_q(2);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture tomogram;
