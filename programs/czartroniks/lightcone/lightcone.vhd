-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Lightcone
-- Author:              czartroniks
--
-- The screen is a spacetime diagram. One stored line is a vibrating string
-- and every scan line is its next instant, so light plucked at the top edge
-- crosses the screen on 45-degree rays and weaves a diamond lattice. The
-- camera picture is the medium: bright is heavy, and where the string is
-- heavy it cannot hold still, so the subject rings in bands that follow its
-- shape, bends the rays and throws reflections. No frame memory.
--
-- Engine:
--   level    luma boxed over 8 pixels (4 at SD), 8 bits above a floor,
--            averaged with the line above (r_lv)
--   mass     level x Mass (x Camera) + Vacuum, 12 bits in 1/16384; Walls
--            Mirror: a wall's mass where the level is over a threshold
--   string   r_w: {u(t), u(t-1)} per pixel, 16-bit signed
--              s    = u(x-1) + u(x+1)          (mirrored at the line's ends)
--              p    = (s x mass + 8192) >> 14
--              loss = (s - 2 u(t-1) + dither) >> k   (on the wave's speed)
--              next = sat(s - p - u(t-1) - loss + edge)
--            interlaced timings take two such steps a line, so the rays
--            stay at 45 degrees; progressive timings pass the first step by
--   top      a field's first line is the still field (4096) plus a comb of
--            two-pixel plucks of alternating sign, drifting with K5
--   edge     the level's change from the line above x Edges, added every line
--   display  (u(x) + u(x-1)) / 2 joins the two interleaved lattices; its size
--            through a two-slope curve is the luma, its sign the tint
--   output   luma drawn toward black, [1 2 1] on Y, U and V
--
-- Latency: 36 clocks in every mode. processing_delay_clks = 36.
--
-- Register map:
--   registers_in(0)    K1 Pluck    how many plucks across the top
--   registers_in(1)    K2 Edges    how hard the picture's edges pluck the string
--   registers_in(2)    K3 Lattice  pluck height: faint weave .. gold, black and blue
--   registers_in(3)    K4 Vacuum   mass everywhere: the whole lattice rings
--   registers_in(4)    K5 Drift    the plucks slide sideways, either way
--   registers_in(5)    K6 Camera   camera strength (scales Mass and Edges)
--   registers_in(6)(0) S7  Look    Glow / Ink
--   registers_in(6)(1) S8  Walls   Soft / Mirror
--   registers_in(6)(2) S9  Colour  Warm-Cool / White
--   registers_in(6)(3) S10 Heavy   Bright / Dark
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Mass    perfect lattice .. the subject rings in tight bands
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture lightcone of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 36;

    -- "cN" = a register that holds pixel k N clocks after data_in carried it.
    constant C_N_S : natural := 28;    -- sync ring   c2 -> c31

    constant C_A0  : integer := 4096;  -- the still field

    ---------------------------------------------------------------------------
    -- Helpers
    ---------------------------------------------------------------------------
    -- a (signed) x g (unsigned), the full product: one add row per bit of g
    function f_mul(a : signed; g : unsigned) return signed is
        constant n : natural := a'length;
        constant m : natural := g'length;
        variable aa  : signed(n downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable acc : signed(n downto 0);
        variable sh  : signed(n downto 0);
        variable p   : signed(n + m - 1 downto 0);
    begin
        aa  := resize(a, n + 1);
        gg  := g;
        acc := (others => '0');
        if gg(0) = '1' then
            acc := aa;
        end if;
        for k in 1 to m - 1 loop
            p(k - 1) := acc(0);
            sh := shift_right(acc, 1);
            if gg(k) = '1' then
                acc := sh + aa;
            else
                acc := sh;
            end if;
        end loop;
        p(n + m - 1 downto m - 1) := acc;
        return p;
    end function;

    -- a held knob follows once it is 4 or more counts away
    function f_move(k, h : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(k, 11)) - signed(resize(h, 11));
        return not (d(10 downto 2) = "000000000" or d(10 downto 2) = "111111111");
    end function;

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);  -- 480i
            when 4          => return to_unsigned(576, 12);   -- 480p
            when 8          => return to_unsigned(960, 12);   -- 576i
            when 12         => return to_unsigned(480, 12);   -- 576p
            when 5 | 6 | 14 => return to_unsigned(384, 12);   -- 720p
            when 1 | 2 | 10 => return to_unsigned(512, 12);   -- 1080i
            when others     => return to_unsigned(256, 12);   -- 1080p
        end case;
    end function;

    -- 18 bits down to 16, held at the rails
    function f_sat(w : signed(17 downto 0)) return signed is
    begin
        if w(17) = '0' and w(16 downto 15) /= "00" then
            return to_signed(32767, 16);
        elsif w(17) = '1' and w(16 downto 15) /= "11" then
            return to_signed(-32768, 16);
        end if;
        return w(15 downto 0);
    end function;

    -- the loss: (speed + dither) >> k, k = 8 + kc
    function f_loss(vel : signed(17 downto 0); z : std_logic_vector(10 downto 0); kc : unsigned(1 downto 0))
        return signed is
        variable d : unsigned(10 downto 0);
        variable t : signed(18 downto 0);
        variable r : signed(10 downto 0);
    begin
        d := unsigned(z);
        if kc < 3 then d(10) := '0'; end if;
        if kc < 2 then d(9)  := '0'; end if;
        if kc < 1 then d(8)  := '0'; end if;
        t := resize(vel, 19) + signed(resize(d, 19));
        case kc is
            when "00"   => r := t(18 downto 8);
            when "01"   => r := resize(t(18 downto 9), 11);
            when "10"   => r := resize(t(18 downto 10), 11);
            when others => r := resize(t(18 downto 11), 11);
        end case;
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_wave is array (0 to 2047) of std_logic_vector(31 downto 0);
    type t_lvl  is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_rs   is array (0 to 255) of std_logic_vector(15 downto 0);

    signal r_w  : t_wave := (others => (others => '0'));   -- the string: u(t) & u(t-1)
    signal r_lv : t_lvl  := (others => (others => '0'));   -- the smoothed level of the line above
    signal r_rs : t_rs   := (others => (others => '0'));   -- syncs alignment

    signal s_wq   : std_logic_vector(31 downto 0) := (others => '0');
    signal s_lq   : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_w  : signal is true;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_rs : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_sd      : std_logic := '0';
    signal s_two     : std_logic := '0';
    signal s_vc      : std_logic_vector(1 downto 0) := "00";   -- lines: 1080 / 720 / 576 / 480
    signal s_slow    : std_logic := '0';
    signal s_r50     : std_logic := '0';
    signal s_vstep_x : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y   : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn : std_logic := '0';
    signal s2_y   : unsigned(9 downto 0) := (others => '0');
    signal s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(35 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(9 downto 0) := (others => '0');
    signal s_first : std_logic := '1';

    -- level and mass
    signal s_yd   : unsigned(9 downto 0) := (others => '0');
    signal s_p1, s_p1a, s_p1b : unsigned(10 downto 0) := (others => '0');
    signal s_p2, s_p2a, s_p2b, s_p2c, s_p2d : unsigned(11 downto 0) := (others => '0');
    signal s_p3   : unsigned(12 downto 0) := (others => '0');
    signal s_lv   : unsigned(9 downto 0) := (others => '0');
    signal s_l8, s_lp, s_new : unsigned(7 downto 0) := (others => '0');
    signal s_la, s_lw : unsigned(10 downto 0) := (others => '0');
    signal s_ed   : signed(8 downto 0) := (others => '0');
    type t_ed is array (13 to 22) of signed(8 downto 0);
    signal s_edd  : t_ed := (others => (others => '0'));
    signal s_e    : signed(12 downto 0) := (others => '0');
    signal s_ma   : signed(12 downto 0) := (others => '0');
    signal s_mb   : signed(12 downto 0) := (others => '0');
    signal s_mc   : signed(13 downto 0) := (others => '0');
    signal s_cam  : unsigned(12 downto 0) := (others => '0');
    signal s_m    : unsigned(11 downto 0) := (others => '0');
    type t_md is array (16 to 21) of unsigned(11 downto 0);
    signal s_md   : t_md := (others => (others => '0'));

    -- the string
    signal s_ra, s_wa : unsigned(10 downto 0) := (others => '0');
    signal s_wn, s_wm : std_logic_vector(31 downto 0) := (others => '0');
    signal s_wo   : signed(15 downto 0) := (others => '0');
    -- first step
    signal s_s1   : signed(16 downto 0) := (others => '0');
    signal s_up1  : signed(15 downto 0) := (others => '0');
    type t_c is array (natural range <>) of signed(15 downto 0);
    signal s_c    : t_c(15 to 18) := (others => (others => '0'));   -- u(t) of the pixel
    signal s_cb   : t_c(16 to 20) := (others => (others => '0'));   -- the second step's u(t-1)
    signal s_a1, s_b1, s_c1, s_d1 : signed(19 downto 0) := (others => '0');
    signal s_vel1, s_x1, s_x1b, s_x1c : signed(17 downto 0) := (others => '0');
    signal s_q1a, s_q1b : signed(23 downto 0) := (others => '0');
    signal s_dmp1 : signed(10 downto 0) := (others => '0');
    signal s_pp1  : signed(15 downto 0) := (others => '0');
    signal s_u1, s_bm : signed(15 downto 0) := (others => '0');
    signal s_bo   : signed(15 downto 0) := (others => '0');
    -- second step
    signal s_s2   : signed(16 downto 0) := (others => '0');
    signal s_up2  : signed(15 downto 0) := (others => '0');
    signal s_bmd  : t_c(21 to 25) := (others => (others => '0'));
    signal s_a2, s_b2, s_c2, s_d2 : signed(19 downto 0) := (others => '0');
    signal s_vel2, s_x2, s_x2b, s_x2c : signed(17 downto 0) := (others => '0');
    signal s_q2a, s_q2b : signed(23 downto 0) := (others => '0');
    signal s_dmp2 : signed(10 downto 0) := (others => '0');
    signal s_pp2  : signed(15 downto 0) := (others => '0');
    signal s_u2, s_u2p : signed(15 downto 0) := (others => '0');
    signal s_lf1, s_lf2 : std_logic_vector(15 downto 0) := x"ACE1";
    signal s_cp   : unsigned(15 downto 0) := (others => '0');
    signal s_wd   : std_logic_vector(31 downto 0);

    -- display
    signal s_vs   : signed(15 downto 0) := (others => '0');
    signal s_mag  : unsigned(14 downto 0) := (others => '0');
    signal s_ng   : std_logic_vector(31 downto 27) := (others => '0');
    signal s_la1, s_lb1 : unsigned(9 downto 0) := (others => '0');
    signal s_lum  : signed(10 downto 0) := (others => '0');
    signal s_l30, s_l31 : unsigned(9 downto 0) := (others => '0');
    signal s_ph   : std_logic := '0';
    signal s_phd  : std_logic_vector(31 downto 30) := (others => '0');
    signal s_kp   : signed(15 downto 0) := (others => '0');
    signal s_cng  : std_logic := '0';
    signal s_cx   : unsigned(9 downto 0) := (others => '0');
    signal s_d    : unsigned(9 downto 0) := (others => '0');
    signal s_iu, s_iv, s_iu1, s_iv1 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_yo, s_w1, s_w2, s_fy : unsigned(9 downto 0) := (others => '0');
    signal s_u1f, s_u2f, s_fu : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_x1f, s_x2f, s_fv : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_sy is array (32 to 35) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- Controls, once a field
    ---------------------------------------------------------------------------
    signal s_sq   : std_logic_vector(6 downto 1) := (others => '0');
    signal s_h1, s_h5 : unsigned(9 downto 0) := (others => '0');
    signal s_k2, s_k3, s_k4, s_k6, s_k12 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_g    : unsigned(8 downto 0) := (others => '0');
    signal s_pl   : signed(12 downto 0) := (others => '0');
    signal s_ph5  : signed(13 downto 0) := (others => '0');
    signal s_el   : signed(13 downto 0) := (others => '0');
    signal s_pk   : unsigned(7 downto 0) := (others => '0');
    signal s_eg   : unsigned(3 downto 0) := (others => '0');
    signal s_kc   : unsigned(1 downto 0) := "11";
    signal s_t1, s_t2 : unsigned(13 downto 0) := (others => '0');
    signal s_dm   : unsigned(12 downto 0) := (others => '0');
    signal s_base : unsigned(11 downto 0) := (others => '0');
    signal s_wall, s_wthr : unsigned(11 downto 0) := (others => '0');
    signal s_inc0, s_inc : unsigned(12 downto 0) := (others => '0');
    signal s_inc2 : unsigned(15 downto 0) := (others => '0');
    signal s_ia, s_ib : signed(15 downto 0) := to_signed(C_A0, 16);
    signal s_stp  : unsigned(14 downto 0) := (others => '0');
    signal s_dng  : std_logic := '0';
    signal s_ph0  : unsigned(15 downto 0) := (others => '0');

    signal s_out : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_vstep_y <= f_vstep_y(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_sd <= '1'; s_vc <= "11"; s_vstep_x <= "100";   -- 480
                when 8 | 12     => s_sd <= '1'; s_vc <= "10"; s_vstep_x <= "100";   -- 576
                when 5 | 6 | 14 => s_sd <= '0'; s_vc <= "01"; s_vstep_x <= "011";   -- 720p
                when others     => s_sd <= '0'; s_vc <= "00"; s_vstep_x <= "010";   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_two <= '1';   -- interlaced: two steps a line
                when others             => s_two <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_slow <= '0'; s_r50 <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_slow <= '0'; s_r50 <= '1';   -- 50
                when 11 | 3 | 9              => s_slow <= '1'; s_r50 <= '1';   -- 25, 24
                when others                  => s_slow <= '1'; s_r50 <= '0';   -- 30
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input side: latch, vertical blanking, Osc source, sync ring
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- c1: input latch (only the luma is used)
            s1_y  <= unsigned(data_in.y);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s_av(1) <= data_in.avid;
            for i in 2 to 35 loop
                s_av(i) <= s_av(i - 1);
            end loop;

            -- vertical blanking = no active video for 1024 clocks
            s_fld <= '0';
            if s_av(1) = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            -- a field's first line (held until that line has left the string's last stage)
            if s_fld = '1' then
                s_first <= '1';
            elsif s_av(28) = '1' and s_av(27) = '0' then
                s_first <= '0';
            end if;

            -- virtual coordinates (1080-line units) for the Osc source
            v_ls := data_in.avid and not s_av(1);
            if v_ls = '1' then
                s_vx <= (others => '0');
                if s_nav(10) = '1' then
                    s_vy <= (others => '0');
                else
                    s_vy <= s_vy + resize(s_vstep_y, 19);
                end if;
            else
                s_vx <= s_vx + resize(s_vstep_x, 13);
            end if;
            v_yi := resize(s_vy(18 downto 8), 12);
            s_o1 <= v_yi + resize(s_fc, 12);
            s_o2 <= v_yi - resize(s_fc & '0', 12);

            -- c2: the source. Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if s_sw(4) = '1' then
                s2_y <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);
            else
                s2_y <= s1_y;
            end if;
            s2_hs <= s1_hs;
            s2_vs <= s1_vs;
            s2_fn <= s1_fn;

            s_wp <= s_wp + 1;
        end if;
    end process;

    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "0000000000000" & s2_fn & s2_vs & s2_hs;
            s_rs_q <= r_rs(to_integer(s_wp - C_N_S));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Level and mass
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(12) = '1' then
                r_lv(to_integer(s_lw)) <= std_logic_vector(s_new);
            end if;
            s_lq <= r_lv(to_integer(s_la));
        end if;
    end process;

    p_lvl : process(clk)
        variable v_yb  : unsigned(9 downto 0);
        variable v_p10 : unsigned(9 downto 0);
        variable v_d   : signed(11 downto 0);
        variable v_l   : signed(8 downto 0);
        variable v_n   : unsigned(8 downto 0);
        variable v_s   : signed(8 downto 0);
        variable v_cm  : signed(21 downto 0);
        variable v_m   : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- c3..c5: box of 8 (two, four, eight); black outside the line
            if s_av(2) = '1' then
                v_yb := s2_y;
            else
                v_yb := to_unsigned(64, 10);
            end if;
            s_yd  <= v_yb;
            s_p1  <= resize(v_yb, 11) + resize(s_yd, 11);
            s_p1a <= s_p1;
            s_p1b <= s_p1a;
            s_p2  <= resize(s_p1, 12) + resize(s_p1b, 12);
            s_p2a <= s_p2;
            s_p2b <= s_p2a;
            s_p2c <= s_p2b;
            s_p2d <= s_p2c;
            if s_sd = '1' then
                s_p3 <= s_p2b & '0';                               -- SD: the middle four
            else
                s_p3 <= resize(s_p2, 13) + resize(s_p2d, 13);
            end if;

            -- the box is centred 3.5 pixels back: it is the level of the pixel that is at c9 now
            -- c10: above black, or below white
            v_p10 := s_p3(12 downto 3);
            if s_sw(3) = '1' then
                v_d := to_signed(940, 12) - signed(resize(v_p10, 12));
            else
                v_d := signed(resize(v_p10, 12)) - to_signed(64, 12);
            end if;
            if v_d(11) = '1' then
                s_lv <= (others => '0');
            else
                s_lv <= unsigned(v_d(9 downto 0));
            end if;

            -- c11: 8 bits above a floor; the line above arrives beside it
            v_l := signed(resize(s_lv(9 downto 2), 9)) - to_signed(28, 9);
            if v_l(8) = '1' then
                s_l8 <= (others => '0');
            else
                s_l8 <= unsigned(v_l(7 downto 0));
            end if;
            if s_av(9) = '1' then
                s_la <= s_la + 1;
            else
                s_la <= (others => '0');
            end if;
            s_lp <= unsigned(s_lq);

            -- c12: averaged with the line above; the change is what an edge adds to the string
            v_n := resize(s_lp, 9) + resize(s_l8, 9) + 1;
            if s_first = '1' then
                s_new <= s_l8;
                s_ed  <= (others => '0');
            else
                s_new <= v_n(8 downto 1);
                s_ed  <= signed(resize(v_n(8 downto 1), 9)) - signed(resize(s_lp, 9));
            end if;
            if s_av(12) = '1' then
                s_lw <= s_lw + 1;
            else
                s_lw <= (others => '0');
            end if;

            -- c13..c15: mass = level x depth + vacuum, or a wall
            v_s  := signed(resize(s_new, 9));
            s_ma <= f_mul(v_s, s_dm(3 downto 0));
            s_mb <= f_mul(v_s, s_dm(7 downto 4));
            s_mc <= f_mul(v_s, s_dm(12 downto 8));
            v_cm := resize(s_ma, 22) + shift_left(resize(s_mb, 22), 4) + shift_left(resize(s_mc, 22), 8);
            s_cam <= unsigned(v_cm(20 downto 8));
            if s_sw(1) = '1' then
                if s_cam >= resize(s_wthr, 13) then
                    s_m <= s_wall;
                else
                    s_m <= s_base;
                end if;
            else
                v_m := resize(s_cam, 14) + resize(s_base, 14);
                if v_m(13 downto 12) /= "00" then
                    s_m <= (others => '1');
                else
                    s_m <= v_m(11 downto 0);
                end if;
            end if;
            s_md(16) <= s_m;
            for i in 17 to 21 loop
                s_md(i) <= s_md(i - 1);
            end loop;

            -- the edge term waits for the second step: c23
            s_edd(13) <= s_ed;
            for i in 14 to 22 loop
                s_edd(i) <= s_edd(i - 1);
            end loop;
            s_e <= f_mul(s_edd(22), s_eg);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The string: one write, one read, the read 14 pixels ahead
    ---------------------------------------------------------------------------
    s_wd <= std_logic_vector(s_u2) & std_logic_vector(to_signed(C_A0, 16)) when s_first = '1' else
            std_logic_vector(s_u2) & std_logic_vector(s_bmd(25));

    p_rw : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(25) = '1' then
                r_w(to_integer(s_wa)) <= s_wd;
            end if;
            s_wq <= r_w(to_integer(s_ra));
        end if;
    end process;

    p_eng : process(clk)
        variable v_a, v_b : signed(15 downto 0);
        variable v_w  : signed(17 downto 0);
        variable v_p  : signed(29 downto 0);
    begin
        if rising_edge(clk) then
            -- c11: read address = the pixel's column; c12 RAM, c13 fabric
            if s_av(11) = '1' then
                s_ra <= s_ra + 1;
            else
                s_ra <= (others => '0');
            end if;
            s_wn <= s_wq;
            s_wm <= s_wn;
            s_wo <= signed(s_wm(31 downto 16));

            ---------------------------------------------------------------
            -- first step (interlaced timings); c14 = the window's centre
            ---------------------------------------------------------------
            -- c15: s = left + right, mirrored at the ends of the line
            v_a := s_wo;
            v_b := signed(s_wn(31 downto 16));
            if s_av(14) = '1' and s_av(15) = '0' then
                v_a := signed(s_wn(31 downto 16));
            end if;
            if s_av(14) = '1' and s_av(13) = '0' then
                v_b := s_wo;
            end if;
            s_s1   <= resize(v_a, 17) + resize(v_b, 17);
            s_up1  <= signed(s_wm(15 downto 0));
            s_c(15) <= signed(s_wm(31 downto 16));
            for i in 16 to 18 loop
                s_c(i) <= s_c(i - 1);
            end loop;

            -- c16: s x mass in four 3-bit rows; the speed; s - u(t-1)
            s_a1 <= f_mul(s_s1, s_m(2 downto 0));
            s_b1 <= f_mul(s_s1, s_m(5 downto 3));
            s_c1 <= f_mul(s_s1, s_m(8 downto 6));
            s_d1 <= f_mul(s_s1, s_m(11 downto 9));
            s_vel1 <= resize(s_s1, 18) - shift_left(resize(s_up1, 18), 1);
            s_x1   <= resize(s_s1, 18) - resize(s_up1, 18);
            if s_two = '1' then
                s_cb(16) <= s_c(15);      -- the second step's u(t-1) is this pixel's u(t)
            else
                s_cb(16) <= s_up1;        -- one step a line: the second step does it, on the stored pair
            end if;
            for i in 17 to 20 loop
                s_cb(i) <= s_cb(i - 1);
            end loop;
            if s_av(16) = '1' then
                s_lf1 <= (s_lf1(0) xor s_lf1(2) xor s_lf1(3) xor s_lf1(5)) & s_lf1(15 downto 1);
            end if;

            -- c17: pair sums; the loss
            s_q1a  <= resize(s_a1, 24) + shift_left(resize(s_b1, 24), 3);
            s_q1b  <= resize(s_c1, 24) + shift_left(resize(s_d1, 24), 3) + 128;
            s_dmp1 <= f_loss(s_vel1, s_lf1(10 downto 0), s_kc);
            s_x1b  <= s_x1;

            -- c18: p = (s x mass + 8192) >> 14
            v_p    := resize(s_q1a, 30) + shift_left(resize(s_q1b, 30), 6);
            s_pp1  <= v_p(29 downto 14);
            s_x1c  <= s_x1b - resize(s_dmp1, 18);

            -- c19: the first step's result (or the stored line itself)
            if s_two = '1' then
                v_w  := s_x1c - resize(s_pp1, 18);
                s_u1 <= f_sat(v_w);
            else
                s_u1 <= s_c(18);
            end if;

            ---------------------------------------------------------------
            -- second step; c20 = the window's centre (s_bm)
            ---------------------------------------------------------------
            s_bm <= s_u1;
            s_bo <= s_bm;

            -- c21
            v_a := s_bo;
            v_b := s_u1;
            if s_av(20) = '1' and s_av(21) = '0' then
                v_a := s_u1;
            end if;
            if s_av(20) = '1' and s_av(19) = '0' then
                v_b := s_bo;
            end if;
            s_s2  <= resize(v_a, 17) + resize(v_b, 17);
            s_up2 <= s_cb(20);
            s_bmd(21) <= s_bm;
            for i in 22 to 25 loop
                s_bmd(i) <= s_bmd(i - 1);
            end loop;

            -- c22
            s_a2 <= f_mul(s_s2, s_md(21)(2 downto 0));
            s_b2 <= f_mul(s_s2, s_md(21)(5 downto 3));
            s_c2 <= f_mul(s_s2, s_md(21)(8 downto 6));
            s_d2 <= f_mul(s_s2, s_md(21)(11 downto 9));
            s_vel2 <= resize(s_s2, 18) - shift_left(resize(s_up2, 18), 1);
            s_x2   <= resize(s_s2, 18) - resize(s_up2, 18);
            if s_av(22) = '1' then
                s_lf2 <= (s_lf2(0) xor s_lf2(2) xor s_lf2(3) xor s_lf2(5)) & s_lf2(15 downto 1);
            end if;

            -- c23
            s_q2a  <= resize(s_a2, 24) + shift_left(resize(s_b2, 24), 3);
            s_q2b  <= resize(s_c2, 24) + shift_left(resize(s_d2, 24), 3) + 128;
            s_dmp2 <= f_loss(s_vel2, s_lf2(14 downto 4), s_kc);
            s_x2b  <= s_x2;

            -- c24: the picture's edges pluck here
            v_p    := resize(s_q2a, 30) + shift_left(resize(s_q2b, 30), 6);
            s_pp2  <= v_p(29 downto 14);
            s_x2c  <= s_x2b - resize(s_dmp2, 18) + resize(s_e, 18);

            -- the top line's comb: phase of the pixel at c24
            if s_av(24) = '1' then
                s_cp <= s_cp + resize(s_inc, 16);
            else
                s_cp <= s_ph0;
            end if;

            -- c25: the new line (the top line of a field is the still field and its plucks)
            v_w := s_x2c - resize(s_pp2, 18);
            if s_first = '1' then
                if s_cp < s_inc2 then
                    s_u2 <= s_ia;
                elsif (s_cp xor x"8000") < s_inc2 then
                    s_u2 <= s_ib;
                else
                    s_u2 <= to_signed(C_A0, 16);
                end if;
            else
                s_u2 <= f_sat(v_w);
            end if;
            if s_av(25) = '1' then
                s_wa  <= s_wa + 1;
                s_u2p <= s_u2;
            else
                s_wa  <= (others => '0');
                s_u2p <= (others => '0');
            end if;

            if s_fld = '1' then
                s_lf1 <= x"ACE1";
                s_lf2 <= x"ACE1";
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Display and output
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_j  : signed(16 downto 0);
        variable v_m  : unsigned(15 downto 0);
        variable v_t  : unsigned(14 downto 0);
        variable v_ca : unsigned(4 downto 0);
        variable v_k  : unsigned(9 downto 0);
        variable v_s  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- c26: the two interleaved lattices joined
            v_j  := resize(s_u2, 17) + resize(s_u2p, 17);
            s_vs <= v_j(16 downto 1);

            -- c27: size and sign
            if s_vs(15) = '1' then
                v_m := unsigned(-resize(s_vs, 16));
                s_ng(27) <= '1';
            else
                v_m := unsigned(s_vs);
                s_ng(27) <= '0';
            end if;
            if v_m(15) = '1' then
                s_mag <= (others => '1');
            else
                s_mag <= v_m(14 downto 0);
            end if;
            for i in 28 to 31 loop
                s_ng(i) <= s_ng(i - 1);
            end loop;

            -- c28: two slopes (1/4 up to 2048, then 1/16), or Ink
            if s_sw(0) = '1' then
                if s_mag(14 downto 10) /= "00000" then
                    s_la1 <= to_unsigned(876, 10);
                else
                    s_la1 <= (others => '0');
                end if;
                s_lb1 <= (others => '0');
            else
                if s_mag(14 downto 11) /= "0000" then
                    s_la1 <= to_unsigned(512, 10);
                    v_t   := s_mag - 2048;
                    if v_t(14 downto 4) > 364 then
                        s_lb1 <= to_unsigned(364, 10);
                    else
                        s_lb1 <= v_t(13 downto 4);
                    end if;
                else
                    s_la1 <= resize(s_mag(10 downto 2), 10);
                    s_lb1 <= (others => '0');
                end if;
            end if;

            -- c29
            s_lum <= signed(resize(s_la1 + s_lb1, 11));

            -- U on even pixels, V on odd (phase of the pixel at c29)
            if s_av(29) = '1' then
                s_ph <= not s_ph;
            else
                s_ph <= '0';
            end if;

            -- c30: the tint, 1/64 of the luma: warm (-20, +12), cool (+17, -22)
            if s_sw(2) = '1' then
                v_ca := (others => '0');
            elsif s_ph = '0' then
                if s_ng(29) = '1' then v_ca := to_unsigned(17, 5); else v_ca := to_unsigned(20, 5); end if;
            else
                if s_ng(29) = '1' then v_ca := to_unsigned(22, 5); else v_ca := to_unsigned(12, 5); end if;
            end if;
            s_kp  <= f_mul(s_lum, v_ca);
            s_cng <= s_ph xor s_ng(29) xor '1';
            s_l30 <= unsigned(s_lum(9 downto 0));
            s_phd(30) <= s_ph;
            s_phd(31) <= s_phd(30);

            -- c31
            v_k := resize(unsigned(s_kp(14 downto 6)), 10);
            if s_cng = '1' then
                s_cx <= to_unsigned(512, 10) - v_k;
            else
                s_cx <= to_unsigned(512, 10) + v_k;
            end if;
            s_l31 <= s_l30;

            -- c32: compose; black / neutral outside the line
            if s_av(31) = '0' then
                s_d  <= (others => '0');
                s_iu <= to_unsigned(512, 10);
                s_iv <= to_unsigned(512, 10);
            else
                s_d <= s_l31;
                if s_phd(31) = '0' then
                    s_iu <= s_cx;
                else
                    s_iv <= s_cx;
                end if;
            end if;

            -- c33: luma drawn toward black (x 13/16); chroma waits
            s_yo  <= to_unsigned(64, 10) + resize(s_d(9 downto 1), 10) + resize(s_d(9 downto 2), 10)
                     + resize(s_d(9 downto 4), 10);
            s_iu1 <= s_iu;
            s_iv1 <= s_iv;

            -- c35: [1 2 1] / 4 on Y, U, V
            s_w1 <= s_yo;
            s_w2 <= s_w1;
            v_s  := resize(s_yo, 12) + resize(s_w1 & '0', 12) + resize(s_w2, 12) + 2;
            s_fy <= v_s(11 downto 2);
            s_u1f <= s_iu1;
            s_u2f <= s_u1f;
            v_s  := resize(s_iu1, 12) + resize(s_u1f & '0', 12) + resize(s_u2f, 12) + 2;
            s_fu <= v_s(11 downto 2);
            s_x1f <= s_iv1;
            s_x2f <= s_x1f;
            v_s  := resize(s_iv1, 12) + resize(s_x1f & '0', 12) + resize(s_x2f, 12) + 2;
            s_fv <= v_s(11 downto 2);

            -- syncs: ring out c31
            s_sy(32) <= s_rs_q(2 downto 0);
            for i in 33 to 35 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;

            -- c36: gate (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if s_av(35) = '1' then
                s_out.y <= std_logic_vector(s_fy);
                s_out.u <= std_logic_vector(s_fv);
                s_out.v <= std_logic_vector(s_fu);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(35);
            s_out.field_n <= s_sy(35)(2);
            s_out.vsync_n <= s_sy(35)(1);
            s_out.hsync_n <= s_sy(35)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Controls: taken once a field in vertical blanking, one small step a clock
    ---------------------------------------------------------------------------
    p_fld : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_p8  : signed(8 downto 0);
        variable v_g10 : signed(9 downto 0);
        variable v_pr  : signed(17 downto 0);
        variable v_v, v_w : unsigned(13 downto 0);
        variable v_dr  : signed(10 downto 0);
        variable v_st  : unsigned(14 downto 0);
        variable v_dm  : unsigned(9 downto 0);
        variable v_b   : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            s_sq <= s_sq(5 downto 1) & s_fld;

            -- step 0: the controls
            if s_fld = '1' then
                v_k := unsigned(registers_in(0));
                if f_move(v_k, s_h1) then
                    s_h1 <= v_k;
                end if;
                v_k := unsigned(registers_in(4));
                if f_move(v_k, s_h5) then
                    s_h5 <= v_k;
                end if;
                s_k2  <= unsigned(registers_in(1));
                s_k3  <= unsigned(registers_in(2));
                s_k4  <= unsigned(registers_in(3));
                s_k6  <= unsigned(registers_in(5));
                s_k12 <= unsigned(registers_in(7));
                s_sw  <= registers_in(6)(4 downto 0);
                if s_slow = '1' then
                    s_fc <= s_fc + 2;
                else
                    s_fc <= s_fc + 1;
                end if;
            end if;

            -- step 1: Camera as a gain 0 .. 256; pluck spacing; drift
            if s_sq(1) = '1' then
                s_g    <= resize(s_k6(9 downto 2), 9) + resize(s_k6(9 downto 9), 9);
                s_inc0 <= resize(s_h1, 13) + 100;
                -- the drift's size and its sign apart (a sum of a sign-extended value with its own shift
                -- puts one net on two inputs of a cell, which the router cannot finish)
                v_dr   := signed(resize(s_h5, 11)) - to_signed(512, 11);
                if v_dr(10) = '1' then
                    v_dm := unsigned(-v_dr(9 downto 0));
                    s_dng <= '1';
                else
                    v_dm := unsigned(v_dr(9 downto 0));
                    s_dng <= '0';
                end if;
                if v_dm < 24 then
                    v_st := (others => '0');
                elsif s_slow = '1' then
                    v_st := resize(v_dm & "000", 15);
                else
                    v_st := resize(v_dm & "00", 15);
                end if;
                if s_r50 = '1' then
                    s_stp <= v_st + resize(v_st(14 downto 2), 15);
                else
                    s_stp <= v_st;
                end if;
                v_b  := resize(s_k3 & "000", 14) + 256;
                s_ia <= to_signed(C_A0, 16) + signed(resize(v_b, 16));
                s_ib <= to_signed(C_A0, 16) - signed(resize(v_b, 16));
            end if;

            -- step 2: Mass x Camera and Edges x Camera, in halves; spacing in this timing's pixels
            if s_sq(2) = '1' then
                v_p8  := signed(resize(s_k12(9 downto 2), 9));
                s_pl  <= f_mul(v_p8, s_g(3 downto 0));
                s_ph5 <= f_mul(v_p8, s_g(8 downto 4));
                v_g10 := signed(resize(s_g, 10));
                s_el  <= f_mul(v_g10, s_k2(9 downto 6));
                case s_vc is
                    when "00"   => s_inc <= s_inc0;
                    when "01"   => s_inc <= s_inc0 + resize(s_inc0(12 downto 1), 13);
                    when others => s_inc <= resize(s_inc0 & '0', 13) + resize(s_inc0(12 downto 1), 13);
                end case;
                if s_dng = '1' then
                    s_ph0 <= s_ph0 - resize(s_stp, 16);
                else
                    s_ph0 <= s_ph0 + resize(s_stp, 16);
                end if;
            end if;

            -- step 3
            if s_sq(3) = '1' then
                v_pr := resize(s_pl, 18) + shift_left(resize(s_ph5, 18), 4);
                s_pk <= unsigned(v_pr(15 downto 8));
                s_eg <= unsigned(s_el(11 downto 8));
                if s_sd = '1' then
                    s_inc <= s_inc + resize(s_inc0(12 downto 3), 13) + resize(s_inc0(12 downto 5), 13);
                end if;
            end if;

            -- steps 4..6: depth and vacuum in this timing's lines (x 4.125 / 9.25 / 14.5 / 21), one add a step
            if s_sq(4) = '1' then
                case s_vc is
                    when "00"   => s_t1 <= resize(s_pk & "00", 14);
                                   s_t2 <= resize(s_k4(9 downto 2) & "00", 14);
                    when "01"   => s_t1 <= resize(s_pk & "000", 14);
                                   s_t2 <= resize(s_k4(9 downto 2) & "000", 14);
                    when others => s_t1 <= resize(s_pk & "0000", 14);
                                   s_t2 <= resize(s_k4(9 downto 2) & "0000", 14);
                end case;
                if s_eg = 0 then
                    s_kc <= "11";
                elsif s_eg < 4 then
                    s_kc <= "10";
                elsif s_eg < 8 then
                    s_kc <= "01";
                else
                    s_kc <= "00";
                end if;
                s_inc2 <= resize(s_inc & '0', 16);
            end if;
            if s_sq(5) = '1' then
                v_v := resize(s_pk, 14);
                v_w := resize(s_k4(9 downto 2), 14);
                case s_vc is
                    when "00"   => s_t1 <= s_t1 + shift_right(v_v, 3);
                                   s_t2 <= s_t2 + shift_right(v_w, 3);
                    when "01"   => s_t1 <= s_t1 + v_v;
                                   s_t2 <= s_t2 + v_w;
                    when "10"   => s_t1 <= s_t1 - shift_left(v_v, 1);
                                   s_t2 <= s_t2 - shift_left(v_w, 1);
                    when others => s_t1 <= s_t1 + shift_left(v_v, 2);
                                   s_t2 <= s_t2 + shift_left(v_w, 2);
                end case;
            end if;
            if s_sq(6) = '1' then
                v_v := resize(s_pk, 14);
                v_w := resize(s_k4(9 downto 2), 14);
                case s_vc is
                    when "00"   => v_v := (others => '0');       v_w := (others => '0');
                    when "01"   => v_v := shift_right(v_v, 2);   v_w := shift_right(v_w, 2);
                    when "10"   => v_v := shift_right(v_v, 1);   v_w := shift_right(v_w, 1);
                    when others => null;
                end case;
                v_v  := s_t1 + v_v;
                v_w  := s_t2 + v_w;
                s_dm   <= v_v(12 downto 0);
                s_base <= v_w(13 downto 2);
                case s_vc is
                    when "00"   => s_wall <= to_unsigned(784, 12);  s_wthr <= to_unsigned(66, 12);
                    when "01"   => s_wall <= to_unsigned(1759, 12); s_wthr <= to_unsigned(148, 12);
                    when "10"   => s_wall <= to_unsigned(2758, 12); s_wthr <= to_unsigned(232, 12);
                    when others => s_wall <= to_unsigned(3995, 12); s_wthr <= to_unsigned(336, 12);
                end case;
            end if;
        end if;
    end process;

end architecture;
