-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Radar v0.1.0 -- Patchbay: a PPI scope.
--
-- The patch:
--   H ramp, V ramp (Range = their gain; S7 Offset moves their origin) -> rectangular-to-polar converter (an
--        11-step CORDIC) -> radius ramp, bearing ramp
--   sawtooth LFO (Sweep) = the antenna; S10 Twin: a second antenna back to back
--   window comparator (sweep - bearing) -> the sweep line; (sweep - bearing) mod one turn -> exponential-decay
--        waveshaper (Persistence) -> the afterglow fan; a short linear decay -> the P7 blue-white flash
--   comparator bank on the radius ramp -> range rings; comparator on the bearing ramp -> bearing lines (S8)
--   noise source, sampled and held per range-bearing cell, re-sampled each pass -> sea clutter (Gain, S9)
--   three drifting target blips; camera luma (box-filtered, slewed) -> soft keyer (Gain) -> echoes (K6)
--        (S11 Osc: a drifting cell field, a weather front); all returns painted by the afterglow
--   everything summed -> P7 phosphor colouriser (Colour): blue-white flash, green, dim yellow-green persistence
--
--   K1  Range        radius ramp gain: the rings spread (0) or tighten (1023), square law
--   K2  Gain         receiver gain: echo key threshold, clutter density and reach
--   K3  Sweep        antenna speed, bipolar, square law, +-8 deadband (centre = parked)
--   K4  Persistence  the decay waveshaper: a short flick .. most of a turn
--   K5  Colour       phosphor: amber, P1 green, P7 (default), blue-white, blends between (16 dithered steps)
--   K6  Camera       echo strength (0 = the black-input picture exactly)
--   S7  Display      Centred / Offset (the origin near the lower-left corner: an off-centre PPI)
--   S8  Grid         On / Off (range rings and bearing lines)
--   S9  Clutter      Sea / Clear
--   S10 Antenna      Single / Twin (two antennas back to back: two sweeps, two fans)
--   S11 Source       Video / Osc
--   P12 POWER        transmitter power: faint short fan, near returns only .. everything returns, the fan
--                    glows round most of the turn, rings bloom, echoes saturate
--
-- Engine: vblank-zone sequencer (one 32-bit serial multiplier, 21 slots, shared knob glide); a per-line V ramp
-- (the CORDIC's quadrant fold); a 34-stage pixel path (CORDIC, comparators, decay ROM,
-- hash, colouriser ROM).  Virtual 1080-line coordinates.  Generated avid; output conditioning (Y, U and V
-- through two [1 2 2 2 2 2 2 2 1]/16 boxes, luma 13/16, a vertical [1 1]/2 with the line above) before the
-- blanking gate.  Colours in the hardware convention (U register = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.radar_pkg.all;
use work.all;

architecture radar of program_top is
    constant C_LAT : integer := 40;   -- = processing_delay_clks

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
    -- x step in h (half virtual px) per pixel: 1080 = 2, 720p = 3, SD = 4 (SD = the centre 1440 virtual px)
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
    function f_tri8(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return (not v(6 downto 0)) & '0'; else return v(6 downto 0) & '0'; end if;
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

    -- a + b (s = '0') or a - b (s = '1') as ONE adder: the inversion plus a carry-in through a low guard bit
    function f_as(a : signed; b : signed; s : std_logic) return signed is
        variable v_m : signed(a'length - 1 downto 0) := (others => s);
        variable v_x, v_y, v_r : signed(a'length downto 0);
    begin
        v_x := a & '1';
        v_y := (b xor v_m) & s;
        v_r := v_x + v_y;
        return v_r(a'length downto 1);
    end function;

    -- luma cell store: one 12-bit vertical-slew state per 8-pixel cell (read a cell ahead of the write)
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
    signal s_h1  : unsigned(15 downto 0) := (others => '0');
    signal s_la, s_lbh : unsigned(11 downto 0) := (others => '0');
    signal s_lg    : unsigned(7 downto 0) := (others => '0');
    signal s_k3    : signed(10 downto 0) := (others => '0');
    signal s_key   : unsigned(7 downto 0) := (others => '0');

    -- sync delay ring (hsync, vsync, field): 64 deep, read 38 behind the write, two registers = C_LAT
    type t_sr is array (0 to 63) of std_logic_vector(3 downto 0);
    signal sr : t_sr := (others => "1111");
    attribute no_rw_check of sr : signal is true;
    signal s_srw   : unsigned(5 downto 0) := (others => '0');
    signal s_srq, s_srf : std_logic_vector(3 downto 0) := "1111";

    -- ROMs (registered address and data)
    signal r_e_a  : unsigned(7 downto 0) := (others => '0');
    signal r_e_q  : unsigned(7 downto 0) := (others => '0');
    signal r_p_a  : unsigned(9 downto 0) := (others => '0');
    signal r_p_q  : std_logic_vector(31 downto 0) := (others => '0');

    -- output filter stores (as the shell)
    type t_dl is array (0 to 15) of std_logic_vector(31 downto 0);
    signal da, db : t_dl := (others => (others => '0'));
    attribute no_rw_check of da : signal is true;
    attribute no_rw_check of db : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_qb, s_fa, s_fb : std_logic_vector(31 downto 0) := (others => '0');
    type t_vy is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_vc is array (0 to 511) of std_logic_vector(15 downto 0);
    signal vy : t_vy := (others => x"10");
    signal vc : t_vc := (others => x"8080");
    attribute no_rw_check of vy : signal is true;
    attribute no_rw_check of vc : signal is true;
    signal v_k17, v_k19 : unsigned(10 downto 0) := (others => '0');
    signal v_qy, v_fy, v_wyd : std_logic_vector(7 downto 0) := x"10";
    signal v_qc, v_fc, v_wcd : std_logic_vector(15 downto 0) := x"8080";
    signal v_wya : unsigned(9 downto 0) := (others => '0');
    signal v_wca : unsigned(8 downto 0) := (others => '0');
    signal v_wye, v_wce : std_logic := '0';
    signal v_py, v_pu, v_pv : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- oscillator source (Source = Osc): three drifting triangle gratings, a cell field
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_od  : unsigned(15 downto 0) := (others => '0');
    signal s_otx, s_oty : unsigned(6 downto 0) := (others => '0');
    signal s_o3  : unsigned(8 downto 0) := (others => '0');
    signal s_osum : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ysr  : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(10 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), switches
    signal s_g1 : unsigned(12 downto 0) := to_unsigned(300 * 8, 13);
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(720 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(640 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal s_off, s_grid, s_clr, s_twin, s_src : std_logic := '0';
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';

    -- per-field values
    signal z_m3  : unsigned(8 downto 0) := (others => '0');
    signal z_ccw : std_logic := '0';
    signal z_m4  : unsigned(9 downto 0) := (others => '0');
    signal z_v4  : signed(12 downto 0) := (others => '0');
    signal z_v5  : signed(17 downto 0) := (others => '0');
    signal z_sd  : std_logic := '0';
    signal c_g   : unsigned(14 downto 0) := to_unsigned(1475, 15);
    signal c_gz  : unsigned(13 downto 0) := (others => '0');
    signal c_sV  : unsigned(18 downto 0) := (others => '0');
    signal c_sU  : unsigned(16 downto 0) := (others => '0');
    signal c_U0  : signed(26 downto 0) := (others => '0');
    signal c_V0  : signed(27 downto 0) := (others => '0');
    signal z_tw  : unsigned(11 downto 0) := (others => '0');
    signal z_tr  : unsigned(7 downto 0) := (others => '0');
    signal c_tw  : unsigned(13 downto 0) := (others => '0');
    signal c_tr1 : unsigned(9 downto 0) := (others => '0');
    signal c_rfg : unsigned(12 downto 0) := (others => '0');
    signal c_kd  : unsigned(10 downto 0) := (others => '0');
    signal c_reach : unsigned(12 downto 0) := (others => '0');
    signal z_g2  : unsigned(9 downto 0) := (others => '0');
    signal c_D   : unsigned(7 downto 0) := (others => '0');
    signal c_rc, c_r3 : unsigned(10 downto 0) := (others => '0');
    signal z_T   : unsigned(7 downto 0) := (others => '0');
    signal z_T6  : unsigned(7 downto 0) := (others => '0');
    signal c_t63 : unsigned(9 downto 0) := (others => '0');
    signal c_cg  : unsigned(7 downto 0) := (others => '0');
    signal c_sp  : unsigned(13 downto 0) := (others => '0');
    signal c_pwo : signed(7 downto 0) := (others => '0');
    signal c_lvl : unsigned(5 downto 0) := (others => '0');
    signal c_lvb : unsigned(5 downto 0) := (others => '0');
    signal c_L1, c_L2 : unsigned(7 downto 0) := (others => '0');
    signal c_k5  : unsigned(9 downto 0) := (others => '0');
    -- sweep LFO
    signal z_th  : unsigned(19 downto 0) := to_unsigned(3200 * 64, 20);   -- search phase, Q6, 0 .. 12288 x 64
    signal z_thn : signed(20 downto 0) := (others => '0');
    signal z_T8  : unsigned(7 downto 0) := (others => '0');
    signal c_ths : unsigned(13 downto 0) := (others => '0');
    signal c_T   : unsigned(7 downto 0) := (others => '0');
    signal c_ccw : std_logic := '0';
    signal c_rph : unsigned(8 downto 0) := (others => '0');
    -- targets
    type t_tq is array (0 to 2) of unsigned(17 downto 0);
    type t_ph is array (0 to 2) of unsigned(11 downto 0);
    type t_u9 is array (0 to 2) of unsigned(8 downto 0);
    signal z_tq  : t_tq := (to_unsigned(1475 * 16, 18), to_unsigned(5284 * 16, 18), to_unsigned(9953 * 16, 18));
    signal z_ph  : t_ph := (to_unsigned(0, 12), to_unsigned(16#550#, 12), to_unsigned(16#AA0#, 12));
    signal c_rtc : t_u9 := (others => (others => '0'));
    constant C_TURN4 : unsigned(17 downto 0) := to_unsigned(12288 * 16, 18);

    -- field serial multiply: acc = a x b (mod 2^32)
    signal f_a   : unsigned(31 downto 0) := (others => '0');
    signal f_b   : unsigned(15 downto 0) := (others => '0');
    signal f_acc : unsigned(31 downto 0) := (others => '0');
    signal z_fa  : signed(17 downto 0) := (others => '0');
    signal z_fb  : unsigned(15 downto 0) := (others => '0');
    signal z_sel : unsigned(4 downto 0) := (others => '0');
    signal z_pre, z_ld : std_logic := '0';

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- line engine and beam
    signal e_v   : signed(27 downto 0) := (others => '0');
    signal e_j   : unsigned(1 downto 0) := (others => '0');
    signal l_x   : signed(17 downto 0) := (others => '0');
    signal l_neg : std_logic := '0';
    signal l_j   : unsigned(1 downto 0) := (others => '0');
    signal b_u   : signed(26 downto 0) := (others => '0');
    signal p_col : unsigned(1 downto 0) := (others => '0');             -- column bits of the stage-30 pixel

    -- CORDIC (stages 2 .. 13)
    type t_c18 is array (2 to 13) of signed(17 downto 0);
    type t_c15 is array (3 to 13) of signed(14 downto 0);
    type t_yw is array (2 to 13) of integer;
    constant C_YW : t_yw := (18, 18, 18, 17, 16, 15, 14, 13, 12, 11, 10, 9);   -- y width after each rotation
    signal cx, cy : t_c18 := (others => (others => '0'));
    signal cz : t_c15 := (others => (others => '0'));

    -- pixel path
    signal p14_th : unsigned(13 downto 0) := (others => '0');
    signal p14_r  : unsigned(16 downto 0) := (others => '0');
    signal p15_rq : signed(17 downto 0) := (others => '0');
    signal p15_d  : signed(14 downto 0) := (others => '0');
    signal p15_db, p16_db, p17_db, p18_db : unsigned(9 downto 0) := (others => '0');
    signal p15_tc, p16_tc, p17_tc : unsigned(9 downto 0) := (others => '0');
    signal p15_tt, p16_tt : std_logic_vector(2 downto 0) := (others => '0');
    signal p15_tk, p16_tk : std_logic := '0';
    signal p16_d  : unsigned(13 downto 0) := (others => '0');
    signal p16_b  : std_logic := '0';
    signal p16_r, p17_r : unsigned(12 downto 0) := (others => '0');
    signal p16_x  : signed(10 downto 0) := (others => '0');
    signal p16_eneg, p16_enear : std_logic := '0';
    signal p16_e9 : unsigned(8 downto 0) := (others => '0');
    signal p17_d, p17_e : unsigned(13 downto 0) := (others => '0');
    signal p17_ps : unsigned(7 downto 0) := (others => '0');
    signal p17_ax : unsigned(10 downto 0) := (others => '0');
    signal p17_face, p17_gt : std_logic := '0';
    signal p17_ed, p17_cl, p17_tb : unsigned(1 downto 0) := (others => '0');
    signal p18_dlt : unsigned(13 downto 0) := (others => '0');
    signal p18_dl  : unsigned(12 downto 0) := (others => '0');
    signal p18_rg  : unsigned(1 downto 0) := (others => '0');
    signal p18_ha  : unsigned(15 downto 0) := (others => '0');
    signal p18_m, p19_m : unsigned(8 downto 0) := (others => '0');
    signal p18_thr, p19_thr : unsigned(7 downto 0) := (others => '0');
    signal p19_lmin : unsigned(12 downto 0) := (others => '0');
    signal p19_sel, p20_sel, p21_sel, p22_sel, p23_sel, p24_sel, p25_sel : std_logic := '0';
    signal p19_pa, p19_pb : unsigned(14 downto 0) := (others => '0');
    signal p19_pc, p20_pc : unsigned(13 downto 0) := (others => '0');
    signal p19_he : unsigned(15 downto 0) := (others => '0');
    signal p20_la : unsigned(12 downto 0) := (others => '0');
    signal p20_lb : unsigned(11 downto 0) := (others => '0');
    signal p20_far, p21_far : std_logic := '0';
    signal p20_q1 : unsigned(18 downto 0) := (others => '0');
    signal p20_cs : unsigned(7 downto 0) := (others => '0');
    signal p20_g  : std_logic := '0';
    signal p21_ls : unsigned(15 downto 0) := (others => '0');
    signal p21_q2 : unsigned(21 downto 0) := (others => '0');
    signal p22_lv, p23_lv, p24_lv, p25_lv : unsigned(1 downto 0) := (others => '0');
    signal p23_rr, p24_rr : unsigned(9 downto 0) := (others => '0');
    signal p24_as : unsigned(7 downto 0) := (others => '0');
    signal p24_ec, p25_ec : unsigned(7 downto 0) := (others => '0');
    signal p25_ret : unsigned(7 downto 0) := (others => '0');
    signal p25_fa, p26_fa : unsigned(7 downto 0) := (others => '0');
    signal p25_asf : unsigned(8 downto 0) := (others => '0');
    signal p25_rv  : unsigned(7 downto 0) := (others => '0');
    signal p25_bv  : unsigned(6 downto 0) := (others => '0');
    signal p26_mh : unsigned(10 downto 0) := (others => '0');
    signal p26_ml : unsigned(9 downto 0) := (others => '0');
    signal p26_rgv, p26_lbv, p26_ef : unsigned(7 downto 0) := (others => '0');
    signal p27_ir  : unsigned(7 downto 0) := (others => '0');
    signal p27_sa, p27_sb : unsigned(9 downto 0) := (others => '0');
    signal p28_s   : unsigned(10 downto 0) := (others => '0');
    signal p28_ir  : unsigned(7 downto 0) := (others => '0');
    signal p29_in  : unsigned(11 downto 0) := (others => '0');
    signal p30_i   : unsigned(7 downto 0) := (others => '0');
    signal p31_a   : unsigned(9 downto 0) := (others => '0');
    -- slow carries (index = stage)
    type t_rg is array (19 to 25) of unsigned(1 downto 0);
    signal p_rg : t_rg := (others => (others => '0'));
    type t_gt is array (18 to 22) of std_logic;
    signal p_gt : t_gt := (others => '0');
    type t_tb is array (18 to 22) of unsigned(1 downto 0);
    signal p_tb : t_tb := (others => (others => '0'));
    type t_cs is array (21 to 22) of unsigned(7 downto 0);
    signal p_cs : t_cs := (others => (others => '0'));
    type t_g is array (21 to 23) of std_logic;
    signal p_g : t_g := (others => '0');
    type t_bz is array (18 to 29) of unsigned(2 downto 0);               -- face, rim code
    signal p_bz : t_bz := (others => (others => '0'));
    signal s_y14, s_u14, s_v14 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning
    signal s_bay, s_bau, s_bav, s_bayd, s_baud, s_bavd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bby, s_bbu, s_bbv, s_bbyd, s_bbud, s_bbvd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah, s_bbh : std_logic_vector(7 downto 0) := (others => '0');
    signal s_y16, s_u16, s_v16 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y18, s_u18, s_v18 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y19, s_u19, s_v19 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y20, s_u20, s_v20 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y21 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u21, s_v21 : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_KY : unsigned(9 downto 0) := unsigned(C_RD_K(31 downto 22));
    constant C_KU : unsigned(9 downto 0) := unsigned(C_RD_K(21 downto 12));
    constant C_KV : unsigned(9 downto 0) := unsigned(C_RD_K(11 downto 2));

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel

    -- Bayer 4x4 (index = row * 4 + column)
    type t_bay is array (0 to 15) of unsigned(3 downto 0);
    constant C_BAY : t_bay := (to_unsigned(0, 4), to_unsigned(8, 4), to_unsigned(2, 4), to_unsigned(10, 4),
                               to_unsigned(12, 4), to_unsigned(4, 4), to_unsigned(14, 4), to_unsigned(6, 4),
                               to_unsigned(3, 4), to_unsigned(11, 4), to_unsigned(1, 4), to_unsigned(9, 4),
                               to_unsigned(15, 4), to_unsigned(7, 4), to_unsigned(13, 4), to_unsigned(5, 4));

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_e_q <= C_RD_EXP(to_integer(r_e_a));
            r_p_q <= C_RD_PAL(to_integer(r_p_a));
        end if;
    end process p_rom;

    -- the syncs: written each clock, read 38 entries behind (never the address being written)
    p_sr : process(clk)
    begin
        if rising_edge(clk) then
            s_srw <= s_srw + 1;
            s_srq <= sr(to_integer(s_srw - 38));
            sr(to_integer(s_srw)) <= '0' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            s_srf <= s_srq;
        end if;
    end process p_sr;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone
    -- clock; the zone is quasi-static but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_t  : unsigned(7 downto 0);
        variable v_y  : signed(20 downto 0);
        variable v_th : signed(20 downto 0);
        variable v_pp : unsigned(13 downto 0);
        variable v_fa : signed(17 downto 0);
        variable v_sq : std_logic;
        variable v_d  : unsigned(9 downto 0);
        variable v_r  : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ysr <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);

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
            elsif s_zc /= 2047 then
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
                s_off  <= registers_in(6)(0);
                s_grid <= registers_in(6)(1);
                s_clr  <= registers_in(6)(2);
                s_twin <= registers_in(6)(3);
                s_src  <= registers_in(6)(4);
                s_xs   <= s_xsr;
                s_ys   <= s_ysr;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);

            -- shared glide (1/8 of the gap per field, +-2 deadband; +-4 on the camera channel): four clocks
            -- per channel, run from the zone start by its own phase / channel counters
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_g1; s_gr <= unsigned(registers_in(0));
                            when 1      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= s_g4; s_gr <= unsigned(registers_in(3));
                            when 3      => s_gm <= s_g5; s_gr <= unsigned(registers_in(4));
                            when 4      => s_gm <= s_g6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= s_gp; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 32 or s_gd < -32 or (z_gc /= 4 and (s_gd > 16 or s_gd < -16)) then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        case to_integer(z_gc) is
                            when 0      => s_g1 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 1      => s_g2 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 2      => s_g4 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 3      => s_g5 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 4      => s_g6 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when others => s_gp <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                        end case;
                        z_gp <= "00";
                        if z_gc = 5 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- serial multiply slots: slot k is decoded at zc = 30 + 32 k, operands at 31 + 32 k, loads at
            -- 32 + 32 k; 16 iterations, the product is stored at 50 + 32 k.  Squares take fb = fa.
            z_pre <= '0';
            if s_zone = '1' and s_zc(4 downto 0) = "11110" and s_zc(10 downto 5) < 20 then
                z_sel <= s_zc(9 downto 5); z_pre <= '1';
            end if;
            z_ld <= z_pre;
            if z_pre = '1' then
                v_sq := '0';
                case to_integer(z_sel) is
                    when 0  => v_fa := signed(resize(s_g1(12 downto 3), 18)); v_sq := '1';
                    when 1 | 5 | 6 | 7 => v_fa := signed(resize(c_g, 18));
                    when 2  => v_fa := signed(resize(c_gz, 18));
                    when 3  => v_fa := resize(z_v4, 18);
                    when 4  => v_fa := z_v5;
                    when 8  => v_fa := signed(resize(z_m4, 18)); v_sq := '1';
                    when 9  => v_fa := signed(resize(f_acc(19 downto 10), 18));
                    when 10 => v_fa := signed(resize(s_gp(12 downto 3), 18)); v_sq := '1';
                    when 11 => v_fa := signed(resize(s_g2(12 downto 3), 18)); v_sq := '1';
                    when 12 | 13 => v_fa := signed(resize(z_g2, 18));
                    when 14 => v_fa := signed(resize(s_g2(12 downto 3), 18));
                    when 15 => v_fa := signed(resize(z_T, 18));
                    when 16 => v_fa := signed(resize(z_m3, 18)); v_sq := '1';
                    when others => v_fa := signed(resize(s_gp(12 downto 3), 18));
                end case;
                z_fa <= v_fa;
                if v_sq = '1' then
                    z_fb <= unsigned(v_fa(15 downto 0));
                else
                    case to_integer(z_sel) is
                        when 1  => z_fb <= to_unsigned(39797, 16);
                        when 2  => z_fb <= resize(s_ys, 16);
                        when 3 | 4 => z_fb <= resize(c_gz, 16);
                        when 5  => z_fb <= to_unsigned(611, 16);
                        when 6  => z_fb <= to_unsigned(563, 16);
                        when 7  => if s_off = '1' then z_fb <= to_unsigned(1700, 16); else z_fb <= to_unsigned(840, 16); end if;
                        when 9  => z_fb <= to_unsigned(1423, 16);
                        when 12 => z_fb <= to_unsigned(300, 16);
                        when 13 => z_fb <= to_unsigned(700, 16);
                        when 14 => z_fb <= to_unsigned(115, 16);
                        when 15 => z_fb <= resize(c_cg, 16);
                        when 17 => z_fb <= to_unsigned(109, 16);
                        when 18 => z_fb <= to_unsigned(26, 16);
                        when others => z_fb <= to_unsigned(115, 16);
                    end case;
                end if;
            end if;
            if z_ld = '1' then
                f_acc <= (others => '0');
                f_a <= unsigned(resize(z_fa, 32));
                f_b <= z_fb;
            else
                if f_b(0) = '1' then f_acc <= f_acc + f_a; end if;
                f_a <= f_a(30 downto 0) & '0';
                f_b <= '0' & f_b(15 downto 1);
            end if;

            if s_zone = '1' then
                -- products, stored at 50 + 32 k
                if s_zc(4 downto 0) = "10010" then
                    case to_integer(s_zc(10 downto 5)) is
                        when 1  => c_g   <= to_unsigned(1475, 15) + f_acc(19 downto 6);
                        when 2  => c_gz  <= f_acc(29 downto 16);
                        when 3  => c_sV  <= f_acc(24 downto 6);
                        when 4  => c_U0  <= signed(f_acc(26 downto 0));
                        when 5  => c_V0  <= signed(f_acc(31 downto 4));
                        when 6  => z_tw  <= resize(f_acc(23 downto 13), 12);
                        when 7  => z_tr  <= f_acc(23 downto 16);
                        when 8  => c_rfg <= f_acc(24 downto 12);
                        when 10 => c_kd  <= to_unsigned(44, 11) + f_acc(20 downto 10);
                        when 11 =>
                            if f_acc(20 downto 7) > 7931 then c_reach <= to_unsigned(8191, 13);
                            else c_reach <= resize(f_acc(19 downto 7), 13) + 260; end if;
                        when 12 => z_g2  <= f_acc(19 downto 10);
                        when 13 =>
                            v_d := resize(f_acc(18 downto 10), 10) + resize(s_gp(12 downto 6), 10) + 24;
                            if v_d > 255 then c_D <= to_unsigned(255, 8); else c_D <= v_d(7 downto 0); end if;
                        when 14 => c_rc  <= to_unsigned(140, 11) + resize(f_acc(19 downto 10), 11);
                        when 15 => z_T   <= to_unsigned(120, 8) - f_acc(17 downto 10);
                        when 16 => z_T6  <= f_acc(15 downto 8);
                        when 17 => c_sp  <= f_acc(17 downto 4);
                        when 18 => c_pwo <= signed(resize(f_acc(16 downto 10), 8)) - 51;
                        when 19 => c_lvl <= to_unsigned(13, 6) + f_acc(14 downto 10);
                        when 20 => c_L1  <= to_unsigned(140, 8) + f_acc(16 downto 10);
                        when others => null;
                    end case;
                end if;
                case to_integer(s_zc) is
                    -- knob decodes and per-mode operands (after the glide), the targets' LFOs
                    when 26 =>
                        z_m3 <= f_bm(unsigned(registers_in(2)));
                        if unsigned(registers_in(2)) < 504 then z_ccw <= '1'; else z_ccw <= '0'; end if;
                        z_m4 <= to_unsigned(1023, 10) - s_g4(12 downto 3);
                        c_cg <= s_g6(12 downto 5);
                        c_k5 <= s_g5(12 downto 3);
                        -- U0 operand: 4 x0 + xs - 4 CX (CX = 840, or 360 offset); V0: (ys - 512 CY) / 8 (CY = 600, or 900)
                        if s_off = '1' then
                            case to_integer(s_xs) is
                                when 4      => z_v4 <= to_signed(-476, 13);
                                when 3      => z_v4 <= to_signed(-1437, 13);
                                when others => z_v4 <= to_signed(-1438, 13);
                            end case;
                            v_y := signed(resize(s_ys, 21)) - to_signed(460800, 21);
                        else
                            case to_integer(s_xs) is
                                when 4      => z_v4 <= to_signed(-2396, 13);
                                when 3      => z_v4 <= to_signed(-3357, 13);
                                when others => z_v4 <= to_signed(-3358, 13);
                            end case;
                            v_y := signed(resize(s_ys, 21)) - to_signed(307200, 21);
                        end if;
                        z_v5 <= resize(shift_right(v_y, 3), 18);
                        if s_ys > 700 then z_sd <= '1'; else z_sd <= '0'; end if;
                        z_tq(0) <= z_tq(0) + to_unsigned(33, 18);
                        z_tq(1) <= z_tq(1) - to_unsigned(20, 18);
                        z_tq(2) <= z_tq(2) + to_unsigned(13, 18);
                        z_ph(0) <= z_ph(0) + 2;
                        z_ph(1) <= z_ph(1) + 1;
                        z_ph(2) <= z_ph(2) + 1;
                    when 27 =>
                        if z_tq(0) >= C_TURN4 then z_tq(0) <= z_tq(0) - C_TURN4; end if;
                        if z_tq(1) >= C_TURN4 then z_tq(1) <= z_tq(1) + C_TURN4; end if;   -- wrapped below zero
                        if z_tq(2) >= C_TURN4 then z_tq(2) <= z_tq(2) - C_TURN4; end if;
                    when 28 =>
                        -- target ranges: r0 - 32 + tri8 / 4, kept as range cells (16 range units)
                        v_t := f_tri8(z_ph(0)(11 downto 4)); v_r := to_unsigned(198, 13) + resize(v_t(7 downto 2), 13); c_rtc(0) <= v_r(12 downto 4);
                        v_t := f_tri8(z_ph(1)(11 downto 4)); v_r := to_unsigned(348, 13) + resize(v_t(7 downto 2), 13); c_rtc(1) <= v_r(12 downto 4);
                        v_t := f_tri8(z_ph(2)(11 downto 4)); v_r := to_unsigned(468, 13) + resize(v_t(7 downto 2), 13); c_rtc(2) <= v_r(12 downto 4);
                    -- derived values, after the products
                    when 1000 =>
                        case to_integer(s_xs) is
                            when 4      => c_sU <= resize(c_gz & "000", 17);
                            when 3      => c_sU <= resize((resize(c_gz, 16) + (c_gz & '0')) & '0', 17);
                            when others => c_sU <= resize(c_gz & "00", 17);
                        end case;
                        c_t63 <= resize(z_T6 & '0', 10);                            -- 2 T6
                        c_L2  <= ('0' & c_L1(7 downto 1)) + resize(c_L1(7 downto 4), 8);
                        c_lvb <= c_lvl - resize(c_lvl(5 downto 2), 6);
                        if z_sd = '1' then
                            c_tw  <= resize(z_tw, 14) + (z_tw & '0');
                            c_tr1 <= resize(z_tr, 10) + (z_tr & '0');
                        else
                            c_tw  <= resize(z_tw, 14);
                            c_tr1 <= resize(z_tr, 10);
                        end if;
                        c_r3  <= c_rc + resize(c_rc(10 downto 1), 11);
                        -- the sweep LFO
                        if z_ccw = '1' then
                            z_thn <= signed(resize(z_th, 21)) - signed(resize(c_sp, 21));
                        else
                            z_thn <= signed(resize(z_th, 21)) + signed(resize(c_sp, 21));
                        end if;
                        c_rph <= c_rph + 2;
                    when 1001 =>
                        if z_thn < 0 then
                            v_th := z_thn + to_signed(786432, 21);
                            z_th <= unsigned(v_th(19 downto 0)); z_T8 <= z_T8 - 1;
                        elsif z_thn >= 786432 then
                            v_th := z_thn - to_signed(786432, 21);
                            z_th <= unsigned(v_th(19 downto 0)); z_T8 <= z_T8 + 1;
                        else
                            z_th <= unsigned(z_thn(19 downto 0));
                        end if;
                    when 1002 =>
                        c_ths <= z_th(19 downto 6);
                        c_T   <= z_T8;
                        c_ccw <= z_ccw;
                    when others => null;
                end case;
            end if;

            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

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
    -- Source side: oscillator (three drifting triangle gratings) or camera luma
    -- ((Y >> 2) - 16), averaged over 8-pixel cells, each cell slewed down the
    -- screen (one pole, 1/32 per line; the state lives in the cell store), then
    -- slewed across by a one-pole filter (1/16 per pixel), scaled by the
    -- camera gain (Osc at twice the camera's) and soft-keyed at the receiver
    -- threshold: key = clamp(2 (L - T)).  All three filters decay, so none needs
    -- a resync.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_p : unsigned(15 downto 0);
        variable v_k : signed(10 downto 0);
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
            s_od  <= ('0' & s_ox(15 downto 1)) + s_oy;
            s_otx <= f_tri7(s_ox(15 downto 8)); s_oty <= f_tri7(s_oy(15 downto 8));
            s_o3  <= resize(s_otx, 9) + resize(s_oty, 9) + resize(f_tri7(s_od(15 downto 8)), 9);
            if s_o3 > 405 then s_osum <= to_unsigned(255, 8);
            elsif s_o3 > 150 then s_osum <= resize(s_o3 - 150, 8);
            else s_osum <= (others => '0'); end if;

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
            -- 3: state += (cell average * 16 - state) / 32
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            v_d := signed(resize(s_old, 13)) + shift_right(v_d, 5);
            s_new   <= unsigned(v_d(11 downto 0));
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);

            -- pixel side: the cell stream (the line above's state), two slews across, gain, key
            s_lv <= unsigned(s_lb_q(11 downto 0));
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 4);
            s_h1 <= unsigned(v_e(15 downto 0));
            s_la  <= s_h1(11 downto 8) * c_cg;
            s_lbh <= s_h1(15 downto 12) * c_cg;
            v_p := resize(s_la, 16) + shift_left(resize(s_lbh, 16), 4);   -- luma x gain
            if s_src = '1' then
                if v_p(15) = '1' then s_lg <= to_unsigned(255, 8); else s_lg <= v_p(14 downto 7); end if;
            else
                s_lg <= v_p(15 downto 8);
            end if;
            s_k3 <= signed(resize(s_lg & '0', 11)) - signed(resize(c_t63, 11));
            v_k := s_k3;
            if v_k < 0 then s_key <= (others => '0');
            elsif v_k > 255 then s_key <= to_unsigned(255, 8);
            else s_key <= unsigned(v_k(7 downto 0)); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Line engine and beam: the V ramp (Q14 range units) latched per line, its
    -- magnitude and sign for the CORDIC's quadrant fold; the H ramp per pixel
    ---------------------------------------------------------------------------
    p_beam : process(clk)
        variable v_v  : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 1010 then
                e_v <= c_V0; e_j <= (others => '0');
            elsif g_start = '1' then
                e_v <= e_v + signed(resize(c_sV, 28));
                e_j <= e_j + 1;
            end if;
            if g_start = '1' then
                v_v := e_v(27 downto 10);
                if v_v > 0 then
                    l_neg <= '1'; l_x <= v_v;
                else
                    l_neg <= '0'; l_x <= -v_v;
                end if;
                l_j <= e_j;
                b_u <= c_U0;
            elsif g_avid = '1' then
                b_u <= b_u + signed(resize(c_sU, 27));
            end if;
            -- the column bits of the stage-30 pixel (for the dither)
            if s_gav_sr(28) = '1' then p_col <= p_col + 1; else p_col <= (others => '0'); end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Rectangular-to-polar converter: vectoring CORDIC, one rotation per stage,
    -- each update one adder (inversion + carry-in).  Input (north, east) =
    -- (-V, U), folded into the right half plane per line; the gain 1.6468 is in
    -- the ramp gain, so cx(13) is the radius (Q4 range units) and cz the bearing
    -- (Q2, 12288 per turn).  The y residue shrinks a bit per rotation, so each
    -- y update runs at its own width (modulo arithmetic: the result fits).
    ---------------------------------------------------------------------------
    p_cordic : process(clk)
        variable v_u  : signed(17 downto 0);
        variable v_sx : signed(17 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- 2: the H ramp, negated with the fold
            v_u := resize(b_u(26 downto 10), 18);
            cy(2) <= f_as(to_signed(0, 18), v_u, l_neg);
            -- 3: rotation 0 (z = +-45 degrees)
            v_n := cy(2)(17);
            cx(3) <= f_as(l_x, cy(2), v_n);
            cy(3) <= f_as(cy(2), l_x, not v_n);
            if v_n = '0' then cz(3) <= to_signed(6144, 15); else cz(3) <= to_signed(-6144, 15); end if;
            -- 4 .. 13: rotations 1 .. 10
            for i in 1 to 10 loop
                v_n := cy(i + 2)(17);
                cx(i + 3) <= f_as(cx(i + 2), shift_right(cy(i + 2), i), v_n);
                v_sx := shift_right(cx(i + 2), i);
                cy(i + 3) <= resize(f_as(cy(i + 2)(C_YW(i + 3) - 1 downto 0), v_sx(C_YW(i + 3) - 1 downto 0), not v_n), 18);
                cz(i + 3) <= f_as(cz(i + 2), signed(resize(C_RD_ATAN(i), 15)), v_n);
            end loop;
        end if;
    end process p_cordic;

    ---------------------------------------------------------------------------
    -- Pixel path (stage 14 = the polar coordinates of the pixel)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_z   : signed(14 downto 0);
        variable v_c   : signed(14 downto 0);
        variable v_p9  : unsigned(8 downto 0);
        variable v_t8  : unsigned(7 downto 0);
        variable v_s   : signed(14 downto 0);
        variable v_e19 : signed(18 downto 0);
        variable v_b10 : unsigned(9 downto 0);
        variable v_u11 : unsigned(10 downto 0);
        variable v_n8, v_b8 : unsigned(7 downto 0);
        variable v_x   : signed(10 downto 0);
        variable v_x12 : signed(11 downto 0);
        variable v_h   : unsigned(15 downto 0);
        variable v_a   : unsigned(15 downto 0);
        variable v_i   : signed(12 downto 0);
        variable v_u   : unsigned(9 downto 0);
        variable v_w   : unsigned(11 downto 0);
        variable v_f   : unsigned(6 downto 0);
        variable v_bay : unsigned(3 downto 0);
        variable v_k   : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- 14: bearing (0 .. 12287) and radius
            v_z := shift_right(cz(13), 2);
            if l_neg = '1' then v_c := to_signed(6144, 15);
            elsif v_z(14) = '1' then v_c := to_signed(12288, 15);
            else v_c := (others => '0'); end if;
            p14_th <= unsigned(v_z(13 downto 0) + v_c(13 downto 0));
            p14_r  <= unsigned(cx(13)(16 downto 0));
            -- 15: rippled radius; sweep - bearing; everything else the bearing gives (grid, hash cell, targets)
            v_p9 := p14_th(8 downto 0) + c_rph;
            if v_p9(8) = '1' then v_t8 := not v_p9(7 downto 0); else v_t8 := v_p9(7 downto 0); end if;
            p15_rq <= signed(resize(p14_r, 18)) + resize(shift_right(signed(v_t8 xor x"80"), 3), 18);
            p15_d  <= signed(resize(c_ths, 15)) - signed(resize(p14_th, 15));
            v_b10 := p14_th(9 downto 0);
            if v_b10(9) = '0' then p15_db <= v_b10;
            else v_u11 := to_unsigned(1024, 11) - resize(v_b10, 11); p15_db <= v_u11(9 downto 0); end if;
            p15_tc <= p14_th(13 downto 4);
            for i in 0 to 2 loop
                if p14_th(13 downto 7) = z_tq(i)(17 downto 11) then p15_tt(i) <= '1'; else p15_tt(i) <= '0'; end if;
            end loop;
            if p14_th(6 downto 5) = "01" or p14_th(6 downto 5) = "10" then p15_tk <= '1'; else p15_tk <= '0'; end if;
            -- 16: (sweep - bearing) mod one turn; radius (range units); ring phase; bezel
            if p15_d(14) = '1' then v_s := p15_d + to_signed(12288, 15); p16_d <= unsigned(v_s(13 downto 0));
            else p16_d <= unsigned(p15_d(13 downto 0)); end if;
            p16_b <= p15_d(14);
            if p15_rq(17) = '1' then p16_r <= (others => '0'); else p16_r <= unsigned(p15_rq(16 downto 4)); end if;
            p16_x <= p15_rq(10 downto 0);
            v_e19 := resize(p15_rq, 19) - signed(resize(c_rfg & "0000", 19));
            p16_eneg <= v_e19(18);
            if v_e19(18 downto 9) = "0000000000" then p16_enear <= '1'; else p16_enear <= '0'; end if;
            p16_e9 <= unsigned(v_e19(8 downto 0));
            p16_db <= p15_db; p16_tc <= p15_tc; p16_tt <= p15_tt; p16_tk <= p15_tk;
            -- 17: the age both ways round (folded for twin antennas); pass; ring |phase|; rim level; clutter and
            --     reach windows; target cells
            if s_twin = '1' and p16_d >= 6144 then p17_d <= p16_d - 6144; else p17_d <= p16_d; end if;
            if s_twin = '1' and p16_d < 6144 then p17_e <= to_unsigned(6144, 14) - p16_d;
            else p17_e <= to_unsigned(12288, 14) - p16_d; end if;
            v_b8 := (others => '0'); v_b8(0) := p16_b;
            if c_ccw = '1' then v_n8 := v_b8 - c_T; else v_n8 := c_T - v_b8; end if;
            if s_twin = '1' then
                v_n8 := v_n8(6 downto 0) & '0';
                if c_ccw = '1' then
                    if p16_d /= 0 and p16_d <= 6144 then v_n8(0) := '1'; end if;
                else
                    if p16_d >= 6144 then v_n8(0) := '1'; end if;
                end if;
            end if;
            p17_ps <= v_n8;
            v_x := p16_x;
            v_x12 := -resize(v_x, 12);
            if v_x(10) = '1' then p17_ax <= unsigned(v_x12(10 downto 0)); else p17_ax <= unsigned(v_x); end if;
            if p16_eneg = '1' then
                p17_face <= '1'; p17_ed <= "00";
            else
                p17_face <= '0';
                if p16_enear = '1' and p16_e9 < resize(c_g(14 downto 7), 9) then p17_ed <= "10";
                elsif p16_enear = '1' and p16_e9 < c_g(14 downto 6) then p17_ed <= "01";
                else p17_ed <= "00"; end if;
            end if;
            if s_clr = '1' then p17_cl <= "00";
            elsif p16_r < resize(c_rc(10 downto 1), 13) then p17_cl <= "11";
            elsif p16_r < resize(c_rc, 13) then p17_cl <= "10";
            elsif p16_r < resize(c_r3, 13) then p17_cl <= "01";
            else p17_cl <= "00"; end if;
            if p16_r < c_reach then p17_gt <= '1'; else p17_gt <= '0'; end if;
            p17_tb <= "00";
            for i in 0 to 2 loop
                if p16_tt(i) = '1' and p16_r(12 downto 4) = c_rtc(i) then
                    if p16_tk = '1' and (p16_r(3 downto 2) = "01" or p16_r(3 downto 2) = "10") then p17_tb <= "10";
                    else p17_tb <= "01"; end if;
                end if;
            end loop;
            p17_r <= p16_r; p17_db <= p16_db; p17_tc <= p16_tc;
            -- 18: afterglow age; distance to the sweep line; ring level; hash 1; line multiplier
            if c_ccw = '1' then
                if p17_d = 0 then p18_dlt <= (others => '0'); else p18_dlt <= p17_e; end if;
            else
                p18_dlt <= p17_d;
            end if;
            if (s_twin = '0' and p17_d < 6144) or (s_twin = '1' and p17_d < 3072) then
                p18_dl <= p17_d(12 downto 0);
            else
                p18_dl <= p17_e(12 downto 0);
            end if;
            if s_grid = '0' or p17_r < 64 then p18_rg <= "00";
            elsif p17_ax < c_tr1 then p18_rg <= "10";
            elsif p17_ax < (c_tr1 & '0') then p18_rg <= "01";
            else p18_rg <= "00"; end if;
            v_n8 := p17_ps + 7;
            v_h := v_n8(4 downto 0) & "01001011101";                                   -- (ps << 11) + 0x3A5D
            p18_ha <= resize(p17_r(12 downto 3), 16) + (p17_tc & "000000") + v_h;
            p18_m <= p17_r(12 downto 4);
            p18_db <= p17_db;
            case p17_cl is
                when "11"   => p18_thr <= c_D;
                when "10"   => p18_thr <= '0' & c_D(7 downto 1);
                when "01"   => p18_thr <= "00" & c_D(7 downto 2);
                when others => p18_thr <= (others => '0');
            end case;
            -- 19: the nearer line (sweep or bearing); decay product partials; hash 2
            if s_grid = '1' and resize(p18_db, 13) < p18_dl then
                p19_lmin <= resize(p18_db, 13); p19_sel <= '0';
            else
                p19_lmin <= p18_dl; p19_sel <= '1';
            end if;
            p19_pa <= c_kd * p18_dlt(6 downto 3);
            p19_pb <= c_kd * p18_dlt(10 downto 7);
            p19_pc <= c_kd * p18_dlt(13 downto 11);
            v_a := p18_ha xor (p18_ha(6 downto 0) & "000000000") xor ("0000000" & p18_ha(15 downto 7));
            v_a := v_a + (v_a(10 downto 0) & "00000");
            v_a := v_a xor ("000000000" & v_a(15 downto 9)) xor (v_a(11 downto 0) & "0000");
            p19_he <= v_a + (v_a(12 downto 0) & "000");
            p19_m <= p18_m; p19_thr <= p18_thr;
            -- 20: line product partials; decay sum 1; hash out, clutter speck
            p20_la <= p19_m * p19_lmin(3 downto 0);
            p20_lb <= p19_m * p19_lmin(6 downto 4);
            if p19_lmin >= 128 then p20_far <= '1'; else p20_far <= '0'; end if;
            p20_sel <= p19_sel;
            p20_q1 <= resize(p19_pa, 19) + shift_left(resize(p19_pb, 19), 4);
            p20_pc <= p19_pc;
            v_h := p19_he xor ("000000" & p19_he(15 downto 6));
            if v_h(7 downto 0) < p19_thr then p20_cs <= to_unsigned(115, 8) + (v_h(11 downto 8) & "000");
            else p20_cs <= (others => '0'); end if;
            p20_g <= v_h(12);
            -- 21: line product; decay sum 2
            p21_ls <= resize(p20_la, 16) + shift_left(resize(p20_lb, 16), 4);
            p21_far <= p20_far; p21_sel <= p20_sel;
            p21_q2 <= resize(p20_q1, 22) + shift_left(resize(p20_pc, 22), 8);
            -- 22: line level; decay ROM address
            if p21_far = '1' then p22_lv <= "00";
            elsif p21_ls < resize(c_tw, 16) then p22_lv <= "11";
            elsif p21_ls < resize(c_tw & '0', 16) then p22_lv <= "10";
            elsif p21_ls < resize(c_tw & "00", 16) then p22_lv <= "01";
            else p22_lv <= "00"; end if;
            p22_sel <= p21_sel;
            v_i := signed(resize(p21_q2(21 downto 10), 13)) - resize(c_pwo, 13);
            if v_i > 255 then r_e_a <= to_unsigned(255, 8);
            elsif v_i < 0 then r_e_a <= (others => '0');
            else r_e_a <= unsigned(v_i(7 downto 0)); end if;
            -- 23: decay ROM (EBR); returns (clutter + targets), gated by the transmitter's reach
            case p_tb(22) is
                when "10"   => v_u := resize(p_cs(22), 10) + 382;
                when "01"   => v_u := resize(p_cs(22), 10) + 192;
                when others => v_u := resize(p_cs(22), 10);
            end case;
            if p_gt(22) = '1' then p23_rr <= v_u; else p23_rr <= (others => '0'); end if;
            p23_lv <= p22_lv; p23_sel <= p22_sel;
            -- 24: decay (fabric copy); echo (the camera key, with grain)
            p24_as <= r_e_q;
            if p_g(23) = '1' then p24_ec <= s_key - ("00" & s_key(7 downto 2)); else p24_ec <= s_key; end if;
            p24_rr <= p23_rr; p24_lv <= p23_lv; p24_sel <= p23_sel;
            -- 25: total return; fan + flash; afterglow sum; ring and bearing levels
            v_u := p24_rr + resize(p24_ec, 10);
            if p24_rr(9) = '1' or v_u > 255 then p25_ret <= to_unsigned(255, 8); else p25_ret <= v_u(7 downto 0); end if;
            if p24_as(7 downto 6) = "11" then v_f := p24_as(5 downto 0) & '0'; else v_f := (others => '0'); end if;   -- the P7 flash
            p25_fa  <= resize(p24_as(7 downto 2), 8) + resize(p24_as(7 downto 3), 8) + resize(v_f(6 downto 1), 8) + 8;
            p25_asf <= resize(p24_as, 9) + resize(v_f, 9);
            p25_rv  <= resize(c_lvl, 8) + resize(p24_as(7 downto 1), 8);
            p25_bv  <= resize(c_lvb, 7) + resize(p24_as(7 downto 2), 7);
            p25_ec <= p24_ec; p25_lv <= p24_lv; p25_sel <= p24_sel;
            -- 26: return x afterglow partials; ring; sweep / bearing line; echo floor
            p26_mh <= p25_asf(8 downto 1) * p25_ret(7 downto 5);
            p26_ml <= p25_asf(8 downto 1) * p25_ret(4 downto 3);
            p26_fa <= p25_fa;
            if p_rg(25) = "10" then p26_rgv <= p25_rv; elsif p_rg(25) = "01" then p26_rgv <= '0' & p25_rv(7 downto 1);
            else p26_rgv <= (others => '0'); end if;
            if p25_sel = '1' then
                case p25_lv is
                    when "11"   => p26_lbv <= c_L1;
                    when "10"   => p26_lbv <= c_L2;
                    when "01"   => p26_lbv <= "00" & c_L1(7 downto 2);
                    when others => p26_lbv <= (others => '0');
                end case;
            else
                case p25_lv is
                    when "11"   => p26_lbv <= resize(p25_bv, 8);
                    when "10"   => p26_lbv <= resize(p25_bv(6 downto 1), 8);
                    when others => p26_lbv <= (others => '0');
                end case;
            end if;
            p26_ef <= resize(p25_ec(7 downto 2), 8) + resize(p25_ec(7 downto 3), 8);
            -- 27: painted returns; partial sums
            v_w := resize(shift_right(resize(p26_mh & "00", 13) + resize(p26_ml, 13), 5), 12);
            p27_ir <= v_w(7 downto 0);
            p27_sa <= resize(p26_fa, 10) + resize(p26_rgv, 10);
            p27_sb <= resize(p26_lbv, 10) + resize(p26_ef, 10);
            -- 28 .. 29: the face's intensity
            p28_s  <= resize(p27_sa, 11) + resize(p27_sb, 11);
            p28_ir <= p27_ir;
            p29_in <= resize(p28_s, 12) + resize(p28_ir, 12);
            -- 30: face mask + rim, clamp
            v_u := (others => '0');
            if p_bz(29)(1 downto 0) = "10" then v_u := to_unsigned(56, 10); elsif p_bz(29)(1 downto 0) = "01" then v_u := to_unsigned(20, 10); end if;
            if p_bz(29)(2) = '1' then v_w := p29_in + resize(v_u, 12); else v_w := resize(v_u, 12); end if;
            if v_w > 255 then p30_i <= to_unsigned(255, 8); else p30_i <= v_w(7 downto 0); end if;
            -- 31: dither (Bayer from the stage-30 column and the line), colouriser address (step x 64 + level)
            v_bay := C_BAY(to_integer(l_j & p_col));
            v_k := resize(c_k5, 11) + resize(v_bay & "00", 11);
            if v_k(10 downto 6) > 15 then p31_a(9 downto 6) <= (others => '1'); else p31_a(9 downto 6) <= v_k(9 downto 6); end if;
            v_w := resize(p30_i, 12) + resize(v_bay(3 downto 2), 12);
            if v_w(9 downto 2) > 63 then p31_a(5 downto 0) <= (others => '1');
            else p31_a(5 downto 0) <= v_w(7 downto 2); end if;
            -- 32: address register; 33: colouriser (EBR)
            r_p_a <= p31_a;
            -- slow carries
            p_rg(19) <= p18_rg;
            p_gt(18) <= p17_gt;
            p_tb(18) <= p17_tb;
            p_cs(21) <= p20_cs; p_g(21) <= p20_g;
            p_bz(18) <= p17_face & p17_ed;
            for k in 20 to 25 loop p_rg(k) <= p_rg(k - 1); end loop;
            for k in 19 to 22 loop p_gt(k) <= p_gt(k - 1); p_tb(k) <= p_tb(k - 1); end loop;
            p_cs(22) <= p_cs(21);
            p_g(22) <= p_g(21); p_g(23) <= p_g(22);
            for k in 19 to 29 loop p_bz(k) <= p_bz(k - 1); end loop;
            -- 34: black off the generated avid
            if s_gav_sr(31) = '0' then
                s_y14 <= C_KY; s_u14 <= C_KU; s_v14 <= C_KV;
            else
                s_y14 <= unsigned(r_p_q(31 downto 22)); s_u14 <= unsigned(r_p_q(21 downto 12)); s_v14 <= unsigned(r_p_q(11 downto 2));
            end if;
            s_bah <= s_bah(6 downto 0) & s_gav_sr(31);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output filter stores
    ---------------------------------------------------------------------------
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= da(to_integer(s_dr));
            da(to_integer(s_dp)) <= "00" & std_logic_vector(s_y14) & std_logic_vector(s_u14) & std_logic_vector(s_v14);
            s_qb <= db(to_integer(s_dr));
            db(to_integer(s_dp)) <= "00" & std_logic_vector(s_y16) & std_logic_vector(s_u16) & std_logic_vector(s_v16);
            s_fa <= s_qa; s_fb <= s_qb;                 -- = the box inputs 8 pixels back
        end if;
    end process p_dl;

    p_vs : process(clk)
        variable v_s : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if s_gav_sr(35) = '1' then v_k17 <= v_k17 + 1; else v_k17 <= (others => '0'); end if;   -- column of the stage-37 pixel
            if s_gav_sr(37) = '1' then v_k19 <= v_k19 + 1; else v_k19 <= (others => '0'); end if;   -- column of the stage-39 pixel
            v_qy <= vy(to_integer(v_k17(10 downto 1)));
            v_qc <= vc(to_integer(v_k17(10 downto 2)));
            v_fy <= v_qy; v_fc <= v_qc;
            v_py <= s_y19; v_pu <= s_u19; v_pv <= s_v19;
            v_wye <= s_gav_sr(37) and v_k19(0);
            v_wya <= v_k19(10 downto 1);
            v_s := resize(s_y19, 11) + resize(v_py, 11); v_wyd <= std_logic_vector(v_s(10 downto 3));
            if s_gav_sr(37) = '1' and v_k19(1 downto 0) = "01" then v_wce <= '1'; else v_wce <= '0'; end if;
            v_wca <= v_k19(10 downto 2);
            v_s := resize(s_u19, 11) + resize(v_pu, 11); v_wcd(15 downto 8) <= std_logic_vector(v_s(10 downto 3));
            v_s := resize(s_v19, 11) + resize(v_pv, 11); v_wcd(7 downto 0) <= std_logic_vector(v_s(10 downto 3));
            if v_wye = '1' then vy(to_integer(v_wya)) <= v_wyd; end if;
            if v_wce = '1' then vc(to_integer(v_wca)) <= v_wcd; end if;
        end if;
    end process p_vs;

    ---------------------------------------------------------------------------
    -- Output conditioning: Y, U and V through two [1 2 2 2 2 2 2 2 1]/16 boxes
    -- (each two adjacent 8-sums; the rack's horizontal softness, and the HD
    -- HDMI bar fix), luma 13/16, a vertical [1 1]/2 with the line above (no
    -- single-row lines), and the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_mx : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- The running 8-sums snap back to the black (the off-avid input of both boxes) once
            -- 8 blank samples are in, so a glitched sample can't offset the colours for good.
            -- box A: stage 35 sums, stage 36 output
            if s_bah = "00000000" then
                s_bay <= C_KY & "000"; s_bau <= C_KU & "000"; s_bav <= C_KV & "000";
            else
                s_bay <= s_bay + s_y14 - unsigned(s_fa(29 downto 20));
                s_bau <= s_bau + s_u14 - unsigned(s_fa(19 downto 10));
                s_bav <= s_bav + s_v14 - unsigned(s_fa(9 downto 0));
            end if;
            s_bayd <= s_bay; s_baud <= s_bau; s_bavd <= s_bav;
            -- box B input: black off the generated avid (what box A gives there anyway)
            if s_gav_sr(33) = '1' then
                v_sc := resize(s_bay, 14) + s_bayd; s_y16 <= v_sc(13 downto 4);
                v_sc := resize(s_bau, 14) + s_baud; s_u16 <= v_sc(13 downto 4);
                v_sc := resize(s_bav, 14) + s_bavd; s_v16 <= v_sc(13 downto 4);
            else
                s_y16 <= C_KY; s_u16 <= C_KU; s_v16 <= C_KV;
            end if;
            s_bbh <= s_bbh(6 downto 0) & s_gav_sr(33);
            -- box B: stage 37 sums, stage 38 output
            if s_bbh = "00000000" then
                s_bby <= C_KY & "000"; s_bbu <= C_KU & "000"; s_bbv <= C_KV & "000";
            else
                s_bby <= s_bby + s_y16 - unsigned(s_fb(29 downto 20));
                s_bbu <= s_bbu + s_u16 - unsigned(s_fb(19 downto 10));
                s_bbv <= s_bbv + s_v16 - unsigned(s_fb(9 downto 0));
            end if;
            s_bbyd <= s_bby; s_bbud <= s_bbu; s_bbvd <= s_bbv;
            v_sc := resize(s_bby, 14) + s_bbyd; s_y18 <= v_sc(13 downto 4);
            v_sc := resize(s_bbu, 14) + s_bbud; s_u18 <= v_sc(13 downto 4);
            v_sc := resize(s_bbv, 14) + s_bbvd; s_v18 <= v_sc(13 downto 4);
            -- 39: luma 13/16
            if s_y18 > 64 then v_dl := s_y18 - 64; else v_dl := (others => '0'); end if;
            s_y19 <= s_y18 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u19 <= s_u18; s_v19 <= s_v18;
            -- 40: vertical mix with the line above
            v_mx := resize(s_y19, 11) + resize(unsigned(v_fy) & "10", 11);             s_y20 <= v_mx(10 downto 1);
            v_mx := resize(s_u19, 11) + resize(unsigned(v_fc(15 downto 8)) & "10", 11); s_u20 <= v_mx(10 downto 1);
            v_mx := resize(s_v19, 11) + resize(unsigned(v_fc(7 downto 0)) & "10", 11);  s_v20 <= v_mx(10 downto 1);
            -- 41: blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y21 <= s_y20; s_u21 <= s_u20; s_v21 <= s_v20;
            else
                s_y21 <= to_unsigned(64, 10); s_u21 <= to_unsigned(512, 10); s_v21 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y21);
    data_out.u       <= std_logic_vector(s_u21);
    data_out.v       <= std_logic_vector(s_v21);
    data_out.hsync_n <= s_srf(0);
    data_out.vsync_n <= s_srf(1);
    data_out.field_n <= s_srf(2);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture radar;
