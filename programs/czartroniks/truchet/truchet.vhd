-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Truchet v0.1.0 -- Straightedge.  Sebastien Truchet's tiles (Memoire sur les combinaisons, 1704): a square cut
-- by its diagonal into a dark and a light triangle, in four orientations, laid out by one of his plates so that
-- large bold figures appear (nested diamonds, zigzags, chains, stars, pinwheels).  Waves of tiles turn: the split
-- line sweeps round each tile's centre (diagonal, to the axis, to the other diagonal), the triangles pass through
-- trapezoids and the plate re-forms into the next figure.  Every edge is a straight line at every moment.
--
--   tile (cx, cy) of side T, local (u, v) from its centre; orientation k from the plate's 4 x 4 table;
--   split angle a = 45 + 90 k + plate-change turn + wave turn + P12 ring turn (1024 units per turn), the normal
--   into the light half;  e1 = u cos a + v sin a (Diagonal: light where e1 >= 0);  Quarter (Douat): also
--   e2 = v cos a - u sin a, light where e1 and e2 agree, distance min(|e1|, |e2|)
--
--   K1  X       lattice pan, +-1.5 tiles            K2  Y   the same, vertically
--   K3  Scale   tile side 42 .. 339 virtual px (exponential; 120 = 16 tiles across at the default)
--   K4  Plate   Nested, Diamond, Zigzag, Chains, Star, Cross, Pinwheel, Windmill (stepped); a change turns every
--               tile to its new orientation through a sweep from the top left to the bottom right
--   K5  Drift   diagonal wave fronts: each tile rests, then turns a quarter as a front passes; centre +-24 = still;
--               2^-12 .. 2^-4 wave period per field
--   K6  Camera  a flat tone step per eighth of each tile (the triangles cut by its diagonals and medians), from the
--               luma at the eighth's anchor relative to the field's mean.  Default 100 %
--   S7  Glide   Off = the knobs act this field;  On = 1/16 of the gap per field (Drift speed 1/8)
--   S8  Split   Diagonal / Quarter (both diagonals: hourglasses and bowties)
--   S9  Tone    Grey (the dark half shaded by its orientation: lit pyramids) / Ink (black and white)
--   S10 Weight  Bold (filled) / Fine (the split lines, and in Grey the tile seams: a zigzag line drawing)
--   S11 Source  Video / Osc (the shell's drifting triangle lattice at twice the camera level)
--   P12 Turn    every split turns 180 P degrees, each diamond ring of tiles (2 tiles wide, about the screen centre)
--               90 g(P) degrees behind the one inside it, g = min(2P, |2P - 1|): the plate, the complementary
--               figure at 50 %, the inverted centre ringed by the other three figures at 100 %
--
-- Sections (the integer model .straightedge_work/rb_truchet/imodel.py mirrors each one):
--   [A] TIMING AND VIRTUAL COORDINATES   timing-ID steps, vblank zone, width, generated avid, sync delay
--   [B] CONTROLS                         +-1 hold, shared glide (S7), switches, Plate zones and change, Drift
--   [C] FIELD SEQUENCER                  one serial multiplier: T / 3, the centre's local coordinates, the
--                                        camera mean and gain; pixel 0 and line 0 brought into their tiles;
--                                        the 16-entry camera step table
--   [L] LINE ENGINE                      the row's local y, tile row, tile centre, ring distance; block rows
--   [P] PIXEL PATH                       beam -> plate, wave, ring -> angle -> cos / sin table -> four small
--                                        products -> split distance -> coverage; the eighth's grid read -> tone
--   [D] SOURCE FIELD                     luma (or Osc) -> 32-px box -> vertical one-pole per block column ->
--                                        4-bit grid (32 virtual px blocks), two banks ping-ponged per field
--   [F] OUTPUT CONDITIONING              luma [1 2 1] / 4, 13/16 toward black, blanking gate; U = V = 512
--
-- Stage numbering: a register "at stage S" holds pixel n at T + S + n (T = the g_start clock).  Pixels
-- 0 .. W + 1 are rendered; output column j is the [1 2 1] filter over pixels j .. j + 2 and lands on screen
-- column j + 4 (the generated avid starts 4 clocks after the delayed source avid), so pixel m sits at screen
-- column m + 3.  s_gav_sr(S - 3) flags pixels 0 .. W - 1 on their way into a stage-S register.  One latency
-- (28) in every mode.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.truchet_pkg.all;
use work.all;

architecture truchet of program_top is
    constant C_LAT : integer := 28;   -- = processing_delay_clks

    -- TOML defaults: the glides start there
    constant C_DEF_K1  : integer := 512;
    constant C_DEF_K2  : integer := 512;
    constant C_DEF_K3  : integer := 512;
    constant C_DEF_K5  : integer := 680;
    constant C_DEF_K6  : integer := 1023;
    constant C_DEF_P12 : integer := 0;
    constant C_TSTEP   : integer := 8;     -- plate change: tau per field
    constant C_TEND    : integer := 640;   -- the end of the sweep

    ---------------------------------------------------------------------------
    -- [A] timing-ID steps
    ---------------------------------------------------------------------------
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
    -- a + b or a - b on ONE carry chain (the low column makes the carry-in)
    function f_addsub(a, b : unsigned; sub : std_logic) return unsigned is
        variable v_a, v_b, v_r : unsigned(a'length + 1 downto 0);
    begin
        v_a := '0' & a & '1';
        if sub = '1' then v_b := '0' & (not b) & '1'; else v_b := '0' & b & '0'; end if;
        v_r := v_a + v_b;
        return v_r(a'length downto 1);
    end function;
    function f_as(a, b : signed; sub : std_logic) return signed is
        variable v_a, v_b, v_r : signed(a'length downto 0);
        variable v_o : signed(a'length - 1 downto 0);
    begin
        v_a := a & '1';
        if sub = '1' then v_b := (not b) & '1'; else v_b := b & '0'; end if;
        v_r := v_a + v_b;
        v_o := v_r(a'length downto 1);
        return v_o;
    end function;
    -- |x| as x xor sign (one's complement)
    function f_oabs(x : signed) return unsigned is
        variable v_x : signed(x'length - 1 downto 0);
        variable v_o : unsigned(x'length - 2 downto 0);
    begin
        v_x := x;
        if v_x(v_x'high) = '1' then v_o := unsigned(not v_x(v_x'high - 1 downto 0));
        else v_o := unsigned(v_x(v_x'high - 1 downto 0)); end if;
        return v_o;
    end function;
    -- a signed distance (Q4 virtual px) saturated to -32 .. 31: all the coverage needs
    function f_sat(x : signed) return signed is
        variable v_x : signed(x'length - 1 downto 0);
        variable v_s : signed(6 downto 0);
        variable v_hi : boolean;
        variable v_lo : boolean;
    begin
        v_x := x;
        v_hi := false; v_lo := false;
        for i in 5 to v_x'high - 1 loop
            if v_x(i) = '1' then v_hi := true; end if;
            if v_x(i) = '0' then v_lo := true; end if;
        end loop;
        if v_x(v_x'high) = '0' and v_hi then v_s := to_signed(31, 7);
        elsif v_x(v_x'high) = '1' and v_lo then v_s := to_signed(-32, 7);
        else v_s := resize(v_x(5 downto 0), 7); end if;
        return v_s;
    end function;
    -- coverage 0 .. 16 from the saturated distance: clamp(8 + 16 d / pixel), pixel = xs / 2 virtual px
    function f_cv(s : signed(6 downto 0); xs : unsigned(2 downto 0)) return unsigned is
        variable v_t : signed(6 downto 0);
        variable v_o : unsigned(4 downto 0);
    begin
        if xs = 2 then v_t := s;
        elsif xs = 4 then v_t := shift_right(s, 1);
        else v_t := shift_right(s, 1) + shift_right(s, 3) + shift_right(s, 5); end if;
        v_t := v_t + 8;
        if v_t(6) = '1' then v_o := (others => '0');
        elsif v_t > 16 then v_o := to_unsigned(16, 5);
        else v_o := unsigned(v_t(4 downto 0)); end if;
        return v_o;
    end function;
    -- the plate table: orientation of tile (cx, cy) in plate p
    function f_plate(p : unsigned(2 downto 0); cy, cx : unsigned(1 downto 0)) return unsigned is
    begin
        return C_TR_PLATE(to_integer(p & cy & cx));
    end function;
    -- the eight tone levels, Y = 64 + 125 level
    function f_lev(l : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(l) is
            when 0 => return to_unsigned(64, 10);
            when 1 => return to_unsigned(189, 10);
            when 2 => return to_unsigned(314, 10);
            when 3 => return to_unsigned(439, 10);
            when 4 => return to_unsigned(564, 10);
            when 5 => return to_unsigned(689, 10);
            when 6 => return to_unsigned(814, 10);
            when others => return to_unsigned(939, 10);
        end case;
    end function;
    -- 125 x d for a level difference d = -7 .. 7
    function f_ld(d : signed(3 downto 0)) return signed is
    begin
        case to_integer(d) is
            when -7 => return to_signed(-875, 11);
            when -6 => return to_signed(-750, 11);
            when -5 => return to_signed(-625, 11);
            when -4 => return to_signed(-500, 11);
            when -3 => return to_signed(-375, 11);
            when -2 => return to_signed(-250, 11);
            when -1 => return to_signed(-125, 11);
            when 1  => return to_signed(125, 11);
            when 2  => return to_signed(250, 11);
            when 3  => return to_signed(375, 11);
            when 4  => return to_signed(500, 11);
            when 5  => return to_signed(625, 11);
            when 6  => return to_signed(750, 11);
            when 7  => return to_signed(875, 11);
            when others => return to_signed(0, 11);
        end case;
    end function;

    attribute no_rw_check : boolean;
    attribute keep : boolean;

    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(10 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- [A] generated avid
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
    signal s_gav_sr   : t_bit_shift := (others => '0');
    signal s_field_q  : std_logic := '1';

    -- [B] knobs: +-1 hold (10 bits), glide (Q3)
    signal h_1 : unsigned(9 downto 0) := to_unsigned(C_DEF_K1, 10);
    signal h_2 : unsigned(9 downto 0) := to_unsigned(C_DEF_K2, 10);
    signal h_3 : unsigned(9 downto 0) := to_unsigned(C_DEF_K3, 10);
    signal h_5 : unsigned(9 downto 0) := to_unsigned(C_DEF_K5, 10);
    signal h_6 : unsigned(9 downto 0) := to_unsigned(C_DEF_K6, 10);
    signal h_p : unsigned(9 downto 0) := to_unsigned(C_DEF_P12, 10);
    signal g_1 : unsigned(12 downto 0) := to_unsigned(C_DEF_K1 * 8, 13);
    signal g_2 : unsigned(12 downto 0) := to_unsigned(C_DEF_K2 * 8, 13);
    signal g_3 : unsigned(12 downto 0) := to_unsigned(C_DEF_K3 * 8, 13);
    signal g_6 : unsigned(12 downto 0) := to_unsigned(C_DEF_K6 * 8, 13);
    signal g_p : unsigned(12 downto 0) := to_unsigned(C_DEF_P12 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(13 downto 0) := (others => '0');
    signal s_gr, s_gh : unsigned(9 downto 0) := (others => '0');
    signal z_gp, z_gc : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_glide : std_logic := '1';
    signal s_quar, s_ink, s_fine, s_src : std_logic := '0';
    signal s_ish3 : std_logic := '1';                              -- the vertical one-pole's shift: 3 (else 2)
    signal s_bank : std_logic := '0';                              -- the grid bank written this field
    signal s_vtg, s_vdd : signed(16 downto 0) := (others => '0');
    signal s_vgs : signed(16 downto 0) := to_signed((C_DEF_K5 - 512) * 64, 17);   -- Drift speed glide, Q6
    -- [B] Plate: the zone, the plate drawn, the plate turned to, the sweep
    signal z_first : std_logic := '1';
    signal z_pz  : unsigned(2 downto 0) := (others => '0');
    signal c_pc, c_pn : unsigned(2 downto 0) := (others => '0');
    signal c_tau : unsigned(9 downto 0) := (others => '0');
    signal z_tn  : unsigned(10 downto 0) := (others => '0');

    -- ROM: 2^(i/256)
    signal r_ex_a : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q, r_exf : unsigned(15 downto 0) := (others => '0');

    -- [C] the serial multiplier and the sequencer's scratch
    signal f_a, f_acc : unsigned(41 downto 0) := (others => '0');
    signal f_b : unsigned(19 downto 0) := (others => '0');
    signal z_fa : unsigned(17 downto 0) := (others => '0');
    signal z_fb : unsigned(16 downto 0) := (others => '0');
    signal z_sx : std_logic := '0';
    signal z_sel, z_selb : unsigned(2 downto 0) := (others => '0');   -- two copies: one per operand mux
    attribute keep of z_sel : signal is true;
    attribute keep of z_selb : signal is true;
    signal z_pre, z_ld : std_logic := '0';
    signal z_av  : unsigned(9 downto 0) := (others => '0');
    signal z_vz, z_vn : std_logic := '1';
    signal z_ls  : unsigned(9 downto 0) := (others => '0');
    signal z_spd : unsigned(13 downto 0) := (others => '0');
    signal z_ssh : unsigned(2 downto 0) := (others => '0');
    signal z_D   : unsigned(19 downto 0) := (others => '0');       -- Drift: 2^18 = one wave period (a quarter turn)
    signal z_oct : unsigned(9 downto 0) := (others => '0');
    signal z_g3x : unsigned(14 downto 0) := (others => '0');
    signal z_fx  : unsigned(15 downto 0) := (others => '0');       -- the centre's tile phase (bit 15 inverted)
    signal z_C   : unsigned(17 downto 0) := (others => '0');
    signal z_l, z_lo : signed(20 downto 0) := (others => '0');
    signal z_lp  : std_logic := '0';
    signal z_kk  : unsigned(7 downto 0) := (others => '0');
    signal z_pix0, z_pk, z_th : signed(20 downto 0) := (others => '0');
    signal z_gmin : unsigned(12 downto 0) := (others => '0');
    signal z_acc : signed(17 downto 0) := (others => '0');
    signal z_ti  : unsigned(4 downto 0) := (others => '0');
    signal z_trun : std_logic := '0';

    -- [C] per-field constants
    signal c_T   : unsigned(16 downto 0) := to_unsigned(30720, 17);   -- tile side, Q8 virtual px
    signal c_T3  : unsigned(16 downto 0) := (others => '0');          -- T / 3, Q8
    signal c_T3i, c_T6i : unsigned(8 downto 0) := (others => '0');    -- T / 3, T / 6, integer virtual px
    signal c_Fs  : signed(20 downto 0) := to_signed(256, 21);         -- the pixel step, Q8
    signal c_Fw  : signed(20 downto 0) := (others => '0');            -- the step less one tile
    signal c_uoff, c_voff : signed(20 downto 0) := (others => '0');   -- local coordinate = decision + offset
    signal c_F0  : signed(20 downto 0) := (others => '0');
    signal c_cx0 : unsigned(7 downto 0) := (others => '0');
    signal c_Xc0 : signed(20 downto 0) := (others => '0');            -- tile centre (+960 vpx), Q8
    signal c_dx0 : signed(11 downto 0) := (others => '0');            -- 16 cx + 8 - 16 Cx (Q4 tiles)
    signal c_Cx4, c_Cy4 : unsigned(5 downto 0) := (others => '0');
    signal c_D10 : unsigned(9 downto 0) := (others => '0');
    signal c_A12 : unsigned(9 downto 0) := (others => '0');
    signal c_B12 : unsigned(8 downto 0) := (others => '0');
    signal c_hw4 : unsigned(7 downto 0) := to_unsigned(16, 8);        -- Fine: half line width, Q4
    signal c_T2h : unsigned(9 downto 0) := (others => '0');           -- half tile, Q2
    signal c_gsum, s_gsum : unsigned(14 downto 0) := (others => '0'); -- the grid's level sum (the camera mean)
    signal c_rm  : unsigned(9 downto 0) := to_unsigned(546, 10);
    signal c_Kq  : unsigned(6 downto 0) := (others => '0');
    signal c_m16 : unsigned(7 downto 0) := (others => '0');
    signal z_cw  : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal z_e7  : unsigned(3 downto 0) := to_unsigned(7, 4);
    signal z_e3  : unsigned(2 downto 0) := to_unsigned(3, 3);
    signal c_tL  : unsigned(2 downto 0) := to_unsigned(7, 3);     -- Grey Bold tones: the light half,
    signal c_tK0 : unsigned(2 downto 0) := to_unsigned(0, 3);     -- the dark half by quadrant 0, 1 / 3, 2
    signal c_tK13 : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal c_tK2 : unsigned(2 downto 0) := to_unsigned(5, 3);
    type t_tb is array (0 to 255) of unsigned(3 downto 0);
    signal tb_ram : t_tb := (others => (others => '0'));
    attribute no_rw_check of tb_ram : signal is true;
    signal tb_q, tb_wd : unsigned(3 downto 0) := (others => '0');
    signal tb_wa : unsigned(3 downto 0) := (others => '0');
    signal tb_we : std_logic := '0';

    -- [L] line engine
    signal e_st  : unsigned(1 downto 0) := (others => '1');
    signal e_wa, e_wb : std_logic := '0';
    signal n_G   : signed(20 downto 0) := (others => '0');
    signal n_cy  : unsigned(7 downto 0) := (others => '0');
    signal n_cyr : unsigned(6 downto 0) := (others => '0');
    signal n_Yc  : signed(20 downto 0) := (others => '0');
    signal n_dy  : signed(11 downto 0) := (others => '0');
    signal n_first, l_first, l_rev : std_logic := '0';
    signal n_yq  : unsigned(12 downto 0) := (others => '0');
    signal n_row, l_row : unsigned(6 downto 0) := (others => '0');
    signal l_v2  : signed(10 downto 0) := (others => '0');
    signal l_av2 : unsigned(9 downto 0) := (others => '0');
    signal l_cy  : unsigned(7 downto 0) := (others => '0');
    signal l_cyr : unsigned(6 downto 0) := (others => '0');
    signal l_Yci : signed(12 downto 0) := (others => '0');
    signal l_ady : unsigned(10 downto 0) := (others => '0');

    -- [P] pixel path
    signal b_F   : signed(20 downto 0) := (others => '0');
    signal b_cx  : unsigned(7 downto 0) := (others => '0');
    signal b_cxr : unsigned(6 downto 0) := (others => '0');
    signal b_Xc  : signed(20 downto 0) := (others => '0');
    signal b_dx  : signed(11 downto 0) := (others => '0');
    signal s2_u2 : signed(10 downto 0) := (others => '0');
    signal s2_kc, s2_kn : unsigned(1 downto 0) := (others => '0');
    signal s2_nab : unsigned(7 downto 0) := (others => '0');
    signal s2_nrel : unsigned(7 downto 0) := (others => '0');
    signal s2_adx : unsigned(10 downto 0) := (others => '0');
    signal s2_Xc : signed(12 downto 0) := (others => '0');
    signal s3_w  : unsigned(9 downto 0) := (others => '0');
    signal s3_tt : signed(10 downto 0) := (others => '0');
    signal s3_dl, s3_kc : unsigned(1 downto 0) := (others => '0');
    signal s3_r  : unsigned(5 downto 0) := (others => '0');
    signal s3_au : unsigned(9 downto 0) := (others => '0');
    signal s3_su : std_logic := '0';
    signal s3_Xc : signed(12 downto 0) := (others => '0');
    signal s4_wt : unsigned(9 downto 0) := (others => '0');
    signal s4_tt : unsigned(8 downto 0) := (others => '0');
    signal s4_br : unsigned(14 downto 0) := (others => '0');
    signal s4_big, s4_su : std_logic := '0';
    signal s4_dl, s4_kc : unsigned(1 downto 0) := (others => '0');
    signal s4_Xc : signed(12 downto 0) := (others => '0');
    signal s5_pt, s5_t12, s5_wt : unsigned(9 downto 0) := (others => '0');
    signal s5_kc : unsigned(1 downto 0) := (others => '0');
    signal s5_ox, s5_oy : unsigned(8 downto 0) := (others => '0');
    signal s5_su : std_logic := '0';
    signal s5_Xc : signed(12 downto 0) := (others => '0');
    signal s6_a1, s6_a2 : unsigned(9 downto 0) := (others => '0');
    signal s6_Xa, s6_Ya : signed(12 downto 0) := (others => '0');
    signal s7_al : unsigned(9 downto 0) := (others => '0');
    signal s7_ga : unsigned(11 downto 0) := (others => '0');
    signal cs_q  : unsigned(15 downto 0) := (others => '0');
    signal gr_q  : unsigned(3 downto 0) := (others => '0');
    signal s8_q, s9_q, s10_q : unsigned(1 downto 0) := (others => '0');
    signal s9_c0, s9_s0 : unsigned(5 downto 0) := (others => '0');
    signal s10_c, s10_s : signed(6 downto 0) := (others => '0');
    signal s10_st : signed(3 downto 0) := (others => '0');
    -- u, v (Q2) carried to the products; |u|, |v| for the seams
    type t_u2 is array (natural range <>) of signed(10 downto 0);
    signal s_u2d : t_u2(3 to 10) := (others => (others => '0'));
    signal s11_au : unsigned(9 downto 0) := (others => '0');
    signal s12_sm : signed(10 downto 0) := (others => '0');
    signal s13_ds : signed(12 downto 0) := (others => '0');
    signal s14_sss, s15_sss : signed(6 downto 0) := (others => '0');
    signal s11_uc_l, s11_uc_h, s11_vs_l, s11_vs_h : signed(15 downto 0) := (others => '0');
    signal s11_vc_l, s11_vc_h, s11_us_l, s11_us_h : signed(15 downto 0) := (others => '0');
    signal s12_uc, s12_vs, s12_vc, s12_us : signed(18 downto 0) := (others => '0');
    signal s13_e1, s13_e2 : signed(15 downto 0) := (others => '0');
    signal s14_a1, s14_a2 : unsigned(14 downto 0) := (others => '0');
    signal s14_same : std_logic := '0';
    signal s14_e1 : signed(15 downto 0) := (others => '0');
    signal s15_m  : unsigned(14 downto 0) := (others => '0');
    signal s15_d1, s15_d2 : signed(9 downto 0) := (others => '0');
    signal s15_same : std_logic := '0';
    signal s15_e1 : signed(15 downto 0) := (others => '0');
    signal s16_dss, s16_l1s, s16_l2s, s16_sss : signed(6 downto 0) := (others => '0');
    signal s17_cov, s17_cl1, s17_cl2, s17_cs : unsigned(4 downto 0) := (others => '0');
    type t_q is array (natural range <>) of unsigned(1 downto 0);
    signal s_qd : t_q(11 to 17) := (others => (others => '0'));
    type t_stp is array (natural range <>) of signed(3 downto 0);
    signal s_std : t_stp(11 to 17) := (others => (others => '0'));
    signal s18_A : unsigned(2 downto 0) := (others => '0');
    signal s18_dl : signed(3 downto 0) := (others => '0');
    signal s18_cf : unsigned(4 downto 0) := (others => '0');
    signal s19_Ay : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s19_dY : signed(10 downto 0) := (others => '0');
    signal s19_cf : unsigned(4 downto 0) := (others => '0');
    signal s20_pa, s20_pb : signed(15 downto 0) := (others => '0');
    signal s20_Ay, s21_Ay : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s21_pr : signed(15 downto 0) := (others => '0');
    signal s22_y : unsigned(9 downto 0) := to_unsigned(64, 10);

    -- [D] source field
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_l8, s_sfirst : unsigned(7 downto 0) := (others => '0');
    signal s_sv, s_svd : std_logic := '0';
    type t_bx is array (0 to 255) of unsigned(7 downto 0);
    signal bx_ram : t_bx := (others => (others => '0'));
    attribute no_rw_check of bx_ram : signal is true;
    signal bx_wp, bx_rp : unsigned(7 downto 0) := (others => '0');
    signal bx_q : unsigned(7 downto 0) := (others => '0');
    signal s_bcnt : unsigned(5 downto 0) := (others => '0');
    signal s_bsum : unsigned(12 downto 0) := (others => '0');
    -- block columns
    signal c_kn0 : unsigned(7 downto 0) := to_unsigned(6, 8);      -- the source's second sample's block phase
    signal c_col0 : unsigned(5 downto 0) := (others => '0');
    signal c_bxlo : unsigned(5 downto 0) := (others => '0');
    signal c_bxhi : unsigned(5 downto 0) := to_unsigned(59, 6);
    signal k_n   : unsigned(7 downto 0) := (others => '0');
    signal k_col, k_evc, e_col : unsigned(5 downto 0) := (others => '0');
    signal k_ev, e_v : std_logic := '0';
    -- the one-pole state per block column (Q8.4)
    type t_st is array (0 to 255) of unsigned(15 downto 0);
    signal st_ram : t_st := (others => (others => '0'));
    attribute no_rw_check of st_ram : signal is true;
    signal st_q, st_wd : unsigned(15 downto 0) := (others => '0');
    signal st_wa : unsigned(5 downto 0) := (others => '0');
    signal st_we : std_logic := '0';
    signal s_eb : unsigned(7 downto 0) := (others => '0');
    signal s_eq : unsigned(11 downto 0) := (others => '0');
    -- the grid: 2 banks x 32 rows x 64 columns x 4 bits
    type t_gr is array (0 to 4095) of unsigned(3 downto 0);
    signal gr_ram : t_gr := (others => (others => '0'));
    attribute no_rw_check of gr_ram : signal is true;
    signal gr_wd : unsigned(3 downto 0) := (others => '0');
    signal gr_wa : unsigned(11 downto 0) := (others => '0');
    signal gr_we : std_logic := '0';

    -- [F] output conditioning
    signal s23_y, s24_y, s25_y, s26_yb : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s26_ya : unsigned(11 downto 0) := (others => '0');
    signal s27_y, s28_y, s29_y : unsigned(9 downto 0) := to_unsigned(64, 10);

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q <= C_TR_EXP(to_integer(r_ex_a));
            r_exf  <= r_ex_q;
        end if;
    end process p_rom;

    -- cos / sin of the split angle within its quadrant (stage 8; the fabric register is stage 9)
    p_csrom : process(clk)
    begin
        if rising_edge(clk) then
            cs_q <= C_TR_CS(to_integer(s7_al(7 downto 0)));
        end if;
    end process p_csrom;

    -- box delay: read 32 samples behind the write
    p_bxram : process(clk)
    begin
        if rising_edge(clk) then
            bx_q <= bx_ram(to_integer(bx_rp));
            if s_sv = '1' then bx_ram(to_integer(bx_wp)) <= s_l8; end if;
        end if;
    end process p_bxram;

    -- one-pole state: read at the column about to end, written three clocks after it ended
    p_stram : process(clk)
    begin
        if rising_edge(clk) then
            st_q <= st_ram(to_integer(resize(k_col, 8)));
            if st_we = '1' then st_ram(to_integer(resize(st_wa, 8))) <= st_wd; end if;
        end if;
    end process p_stram;

    -- the camera step table: written in the zone, read with the grid's own output (stage 9)
    p_tbram : process(clk)
    begin
        if rising_edge(clk) then
            tb_q <= tb_ram(to_integer(resize(gr_q, 8)));
            if tb_we = '1' then tb_ram(to_integer(resize(tb_wa, 8))) <= tb_wd; end if;
        end if;
    end process p_tbram;

    -- the grid: the pixel path reads the bank written last field, the source writes the other
    p_grram : process(clk)
    begin
        if rising_edge(clk) then
            gr_q <= gr_ram(to_integer(s7_ga));
            if gr_we = '1' then gr_ram(to_integer(gr_wa)) <= gr_wd; end if;
        end if;
    end process p_grram;

    ---------------------------------------------------------------------------
    -- [A] TIMING AND VIRTUAL COORDINATES + [B] CONTROLS + [C] the per-field
    -- sequencer (one small operation per zone clock; the zone is quasi-static
    -- but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_d  : signed(10 downto 0);
        variable v_v  : signed(10 downto 0);
        variable v_n11 : signed(10 downto 0);
        variable v_k  : unsigned(9 downto 0);
        variable v_t  : unsigned(19 downto 0);
        variable v_s  : signed(20 downto 0);
        variable v_g  : unsigned(13 downto 0);
        variable v_h  : unsigned(12 downto 0);
        variable v_a  : signed(17 downto 0);
        variable v_e  : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- [A] timing ID -> steps (decoded free-running)
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);

            -- [A] vblank zone: no avid for 1024 clocks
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

            -- [A] width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- [A][B] per-field latches; the grid banks swap here (once per field: the zone needs 1024
            -- clocks without active video, so serrated vsync cannot fire it twice)
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_glide <= registers_in(6)(0);
                s_quar  <= registers_in(6)(1);
                s_ink   <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                s_bank  <= not s_bank;
                c_gsum  <= s_gsum;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9); c_Fs <= to_signed(512, 21); c_rm <= to_unsigned(728, 10);
                                   c_bxlo <= to_unsigned(7, 6); c_bxhi <= to_unsigned(51, 6); c_col0 <= to_unsigned(7, 6);
                                   c_kn0 <= to_unsigned(68 + 8, 8);
                    when 3      => s_oxs <= to_unsigned(153, 9); c_Fs <= to_signed(384, 21); c_rm <= to_unsigned(546, 10);
                                   c_bxlo <= to_unsigned(0, 6); c_bxhi <= to_unsigned(59, 6); c_col0 <= to_unsigned(0, 6);
                                   c_kn0 <= to_unsigned(3 + 6, 8);
                    when others => s_oxs <= to_unsigned(102, 9); c_Fs <= to_signed(256, 21); c_rm <= to_unsigned(546, 10);
                                   c_bxlo <= to_unsigned(0, 6); c_bxhi <= to_unsigned(59, 6); c_col0 <= to_unsigned(0, 6);
                                   c_kn0 <= to_unsigned(2 + 4, 8);
                end case;
                if s_ys <= 512 then s_ish3 <= '1'; else s_ish3 <= '0'; end if;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= resize(shift_right(resize(s_ys, 19) * to_unsigned(121, 7), 8), 10);

            -- [B] shared hold + glide, five clocks per channel.  Hold: the knob moves the held value only by
            -- 2 counts or more (or to either end).  Glide On: 1/16 of the gap per field, never slower than
            -- one step (1/8 count; X and Y two steps), landing exactly.  Glide Off: the held value, this field.
            if s_zgo = '1' then
                z_gp <= "000"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case to_integer(z_gp) is
                    when 0 =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= g_1; s_gh <= h_1; s_gr <= unsigned(registers_in(0));
                            when 1      => s_gm <= g_2; s_gh <= h_2; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= g_3; s_gh <= h_3; s_gr <= unsigned(registers_in(2));
                            when 3      => s_gm <= g_6; s_gh <= h_6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= g_p; s_gh <= h_p; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "001";
                    when 1 =>
                        v_d := signed(resize(s_gr, 11)) - signed(resize(s_gh, 11));
                        if s_gr = 0 or s_gr = 1023 or v_d > 1 or v_d < -1 then s_gh <= s_gr; end if;
                        z_gp <= "010";
                    when 2 =>
                        s_gd <= signed(resize(s_gh & "000", 14)) - signed(resize(s_gm, 14));
                        z_gp <= "011";
                    when 3 =>
                        if s_glide = '1' then
                            if z_gc(2 downto 1) = "00" then                -- X, Y: at least 2 steps
                                if s_gd > 32 or s_gd < -32 then s_gd <= shift_right(s_gd, 4);
                                elsif s_gd > 2 then s_gd <= to_signed(2, 14);
                                elsif s_gd < -2 then s_gd <= to_signed(-2, 14);
                                end if;
                            else
                                if s_gd > 16 or s_gd < -16 then s_gd <= shift_right(s_gd, 4);
                                elsif s_gd > 1 then s_gd <= to_signed(1, 14);
                                elsif s_gd < -1 then s_gd <= to_signed(-1, 14);
                                end if;
                            end if;
                        end if;
                        z_gp <= "100";
                    when others =>
                        case to_integer(z_gc) is
                            when 0      => g_1 <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_1 <= s_gh;
                            when 1      => g_2 <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_2 <= s_gh;
                            when 2      => g_3 <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_3 <= s_gh;
                            when 3      => g_6 <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_6 <= s_gh;
                            when others => g_p <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_p <= s_gh;
                        end case;
                        z_gp <= "000";
                        if z_gc = 4 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- [C] serial products: a slot is decoded at zc = P (below), its operands are pre-muxed one
            -- clock later, it loads the clock after that, runs 20 iterations and is stored at P + 24.
            z_pre <= '0';
            if s_zone = '1' then
                case to_integer(s_zc) is
                    when 60  => z_sel <= to_unsigned(1, 3); z_selb <= to_unsigned(1, 3); z_pre <= '1';   -- T / 3
                    when 88  => z_sel <= to_unsigned(2, 3); z_selb <= to_unsigned(2, 3); z_pre <= '1';   -- centre x
                    when 150 => z_sel <= to_unsigned(2, 3); z_selb <= to_unsigned(2, 3); z_pre <= '1';   -- centre y
                    when 212 => z_sel <= to_unsigned(3, 3); z_selb <= to_unsigned(3, 3); z_pre <= '1';   -- Kq
                    when 240 => z_sel <= to_unsigned(4, 3); z_selb <= to_unsigned(4, 3); z_pre <= '1';   -- mean
                    when 268 => z_sel <= to_unsigned(5, 3); z_selb <= to_unsigned(5, 3); z_pre <= '1';   -- Kq m
                    when 296 => z_sel <= to_unsigned(3, 3); z_selb <= to_unsigned(6, 3); z_pre <= '1';   -- K6 min(m, 64)
                    when others => null;
                end case;
            end if;
            z_ld <= z_pre;
            if z_pre = '1' then
                z_sx <= '0';
                case to_integer(z_sel) is
                    when 1 => z_fa <= resize(c_T, 18);
                    -- signed operands are sign-extended into the 42-bit shifter: the product is exact mod 2^42
                    when 2 => z_fa <= unsigned(resize(signed((not z_fx(15)) & z_fx(14 downto 0)), 18)); z_sx <= '1';
                    when 3 => z_fa <= resize(g_6, 18);
                    when 4 => z_fa <= resize(c_gsum, 18);
                    when others => z_fa <= resize(c_Kq, 18);
                end case;
                case to_integer(z_selb) is
                    when 1 => z_fb <= to_unsigned(21845, 17);
                    when 2 => z_fb <= resize(c_T, 17);
                    when 3 => z_fb <= to_unsigned(74, 17);
                    when 4 => z_fb <= resize(c_rm, 17);
                    when 5 => z_fb <= resize(c_m16, 17);
                    when others =>
                        if c_m16 > 64 then z_fb <= to_unsigned(64, 17); else z_fb <= resize(c_m16, 17); end if;
                end case;
            end if;
            if z_ld = '1' then
                f_acc <= (others => '0');
                if z_sx = '1' then f_a <= unsigned(resize(signed(z_fa), 42)); else f_a <= resize(z_fa, 42); end if;
                f_b <= resize(z_fb, 20);
            else
                if f_b(0) = '1' then f_acc <= f_acc + f_a; end if;
                f_a <= f_a(40 downto 0) & '0';
                f_b <= '0' & f_b(19 downto 1);
            end if;

            -- bring the local coordinate into its tile: 32 conditional steps of one tile (zc 114 .. 145 for x,
            -- 176 .. 207 for y; the window flag is registered so the range decode is off the adder's path)
            if (s_zc >= 113 and s_zc <= 144) or (s_zc >= 175 and s_zc <= 206) then z_lp <= '1'; else z_lp <= '0'; end if;
            if z_lp = '1' and z_l < z_lo then z_l <= z_l + signed(resize(c_T, 21)); z_kk <= z_kk + 1; end if;

            -- the camera step table: 16 entries, one per clock: clamp((acc + 512) >> 10, -7, 7)
            tb_we <= z_trun; tb_wa <= z_ti(3 downto 0);
            if z_trun = '1' then
                v_a := z_acc + 512;
                if v_a(17) = '0' and v_a(16 downto 13) /= "0000" then tb_wd <= "0111";
                elsif v_a(17) = '1' and v_a(16 downto 13) /= "1111" then tb_wd <= "1001";
                elsif v_a(13 downto 10) = "1000" then
                    if v_a(17) = '1' then tb_wd <= "1001"; else tb_wd <= "0111"; end if;
                else tb_wd <= unsigned(v_a(13 downto 10)); end if;
                z_acc <= z_acc + signed(resize(c_Kq & "0000", 18));
                if z_ti = 15 then z_trun <= '0'; end if;
                z_ti <= z_ti + 1;
            end if;

            -- the centre's local coordinate + pixel / line 0's offset (zc 112 for x, 174 for y), then counted
            -- down from the centre's tile in the loop above
            if s_zone = '1' and (s_zc = 112 or s_zc = 174) then
                z_l <= resize(signed(f_acc(35 downto 16)), 21) + z_pix0;
                z_kk <= to_unsigned(0, 8) - z_kk;
            end if;

            if s_zone = '1' then
                case to_integer(s_zc) is
                    -- [B] Drift: hold, then the speed glide (1/8 of the gap per field), Q6
                    when 33 =>
                        v_d := signed(resize(unsigned(registers_in(4)), 11)) - signed(resize(h_5, 11));
                        if unsigned(registers_in(4)) = 0 or unsigned(registers_in(4)) = 1023 or v_d > 1 or v_d < -1 then
                            h_5 <= unsigned(registers_in(4));
                        end if;
                    when 34 => s_vtg <= shift_left(resize(signed('0' & h_5) - 512, 17), 6);
                    when 35 => s_vdd <= s_vtg - s_vgs;
                    when 36 =>
                        if s_glide = '1' then s_vgs <= s_vgs + shift_right(s_vdd, 3);
                        else s_vgs <= s_vtg; end if;
                    -- [B] Drift speed: |v| < 24 still; else 2^-12 .. 2^-4 wave period per field
                    when 37 =>
                        v_v := resize(shift_right(s_vgs, 6), 11);
                        z_vn <= v_v(10);
                        v_n11 := -v_v;
                        if v_v(10) = '1' then z_av <= unsigned(v_n11(9 downto 0)); else z_av <= unsigned(v_v(9 downto 0)); end if;
                        -- [B] Plate: eight zones; a new zone is taken 8 counts inside it, at either end, or on
                        -- the first field
                        v_k := unsigned(registers_in(3));
                        if z_first = '1' or v_k = 0 or v_k = 1023 or (v_k(6 downto 0) >= 8 and v_k(6 downto 0) <= 119) then
                            z_pz <= v_k(9 downto 7);
                        end if;
                        -- Scale: 104 + 3/4 of the knob, in 1/256 octaves above 32 virtual px
                        z_g3x <= shift_left(resize(g_3, 15), 2) - resize(g_3, 15);
                    when 38 =>
                        if z_av < 24 then z_vz <= '1'; z_av <= (others => '0');
                        else z_vz <= '0'; z_av <= z_av - 24; end if;
                        z_oct <= to_unsigned(104, 10) + resize(z_g3x(14 downto 5), 10);
                        -- [B] the plate change: start a sweep, step it, or finish it
                        z_tn <= resize(c_tau, 11) + C_TSTEP;
                    when 39 =>
                        z_ls <= z_av + shift_right(z_av, 5);
                        if z_first = '1' then
                            c_pc <= z_pz; c_pn <= z_pz; c_tau <= (others => '0');
                        elsif c_tau = 0 then
                            if z_pz /= c_pc then c_pn <= z_pz; c_tau <= to_unsigned(C_TSTEP, 10); end if;
                        elsif z_tn >= C_TEND then
                            c_pc <= c_pn; c_tau <= (others => '0');
                        else
                            c_tau <= z_tn(9 downto 0);
                        end if;
                        z_first <= '0';
                    when 40 => r_ex_a <= z_ls(5 downto 0) & "00";
                    when 41 =>
                        r_ex_a <= z_oct(7 downto 0);
                        -- P12: the centre ring's turn 180 P, the step per ring 45 min(2P, |2P - 1|)
                        v_g := resize(g_p, 14) + 8;
                        c_A12 <= v_g(13 downto 4);
                        if g_p >= 4092 then z_gmin <= g_p - 4092; else z_gmin <= to_unsigned(4092, 13) - g_p; end if;
                    when 42 =>
                        if g_p < z_gmin then v_h := g_p + 8; else v_h := z_gmin + 8; end if;
                        c_B12 <= v_h(12 downto 4);
                    when 43 =>
                        if z_vz = '1' then z_spd <= (others => '0');
                        else z_spd <= resize(r_exf(15 downto 9), 14); end if;
                        z_ssh <= z_ls(8 downto 6);
                    when 44 =>
                        case to_integer(z_oct(9 downto 8)) is
                            when 0      => c_T <= resize(r_exf(15 downto 2), 17);
                            when 1      => c_T <= resize(r_exf(15 downto 1), 17);
                            when 2      => c_T <= resize(r_exf, 17);
                            when others => c_T <= resize(r_exf & '0', 17);
                        end case;
                        case to_integer(z_ssh) is
                            when 0      => null;
                            when 1      => z_spd <= shift_left(z_spd, 1);
                            when 2      => z_spd <= shift_left(z_spd, 2);
                            when 3      => z_spd <= shift_left(z_spd, 3);
                            when 4      => z_spd <= shift_left(z_spd, 4);
                            when 5      => z_spd <= shift_left(z_spd, 5);
                            when 6      => z_spd <= shift_left(z_spd, 6);
                            when others => z_spd <= shift_left(z_spd, 7);
                        end case;
                    when 45 =>
                        z_D <= f_addsub(z_D, resize(z_spd, 20), z_vn);
                        c_Fw <= c_Fs - signed(resize(c_T, 21));
                        z_lo <= -signed(resize(c_T(16 downto 1), 21));
                        z_th <= signed(resize(c_T, 21)) - signed(resize(c_T(16 downto 1), 21));
                    when 46 =>
                        c_D10 <= z_D(19 downto 10);
                        c_uoff <= z_th - c_Fs;
                        c_voff <= z_th - signed(resize(s_ys, 21));
                        c_T2h <= c_T(16 downto 7);
                    when 47 =>                        -- Fine: half line width T / 32, at least one pixel (Q4)
                        if c_T(16 downto 9) > resize(s_xs & "000", 8) then c_hw4 <= c_T(16 downto 9);
                        else c_hw4 <= resize(s_xs & "000", 8); end if;
                    -- the lattice coordinate of the screen centre, Q16 tiles: 2 -+ 1.5 (g - 4096) / 4096
                    when 48 =>
                        v_s := signed(resize(g_1 & "0000", 21)) + signed(resize(g_1 & "000", 21));        -- 24 g1
                        v_s := to_signed(229376, 21) - v_s;                                                 -- 131072 - 24 (g1 - 4096)
                        z_C <= unsigned(v_s(17 downto 0));
                    when 49 =>
                        z_fx <= z_C(15 downto 0); c_Cx4 <= z_C(17 downto 12);
                        z_kk <= resize(z_C(17 downto 16), 8);
                    when 84 =>
                        c_T3 <= f_acc(32 downto 16);
                    when 85 =>
                        c_T3i <= c_T3(16 downto 8); c_T6i <= resize(c_T3(16 downto 9), 9);
                    -- pixel 0: the centre's local x + pixel 0's offset, then into its tile
                    when 111 =>
                        case to_integer(s_xs) is                -- and that + 960 virtual px
                            when 4      => z_pix0 <= to_signed(-182528, 21); z_pk <= to_signed(63232, 21);
                            when 3      => z_pix0 <= to_signed(-244416, 21); z_pk <= to_signed(1344, 21);
                            when others => z_pix0 <= to_signed(-244864, 21); z_pk <= to_signed(896, 21);
                        end case;
                    when 146 =>
                        c_F0 <= z_l - c_uoff;
                        c_Xc0 <= z_pk - z_l;
                        c_cx0 <= to_unsigned(0, 8) - z_kk;
                    when 147 =>
                        c_dx0 <= signed(resize(c_cx0 & "0000", 12)) + 8 - signed(resize(c_Cx4, 12));
                        -- line 0
                        v_s := signed(resize(g_2 & "0000", 21)) + signed(resize(g_2 & "000", 21));        -- 24 g2
                        v_s := v_s + 32768;                                                                 -- 131072 + 24 (g2 - 4096)
                        z_C <= unsigned(v_s(17 downto 0));
                    when 148 =>
                        z_fx <= z_C(15 downto 0); c_Cy4 <= z_C(17 downto 12);
                        z_kk <= resize(z_C(17 downto 16), 8);
                    when 173 =>
                        z_pix0 <= signed(resize(s_ys(11 downto 1), 21)) - 138240;
                    when 174 =>
                        z_pk <= z_pix0 + 131072;                -- + 512 virtual px
                    -- the camera: gain Kq = 74 K6 / 8192 (Q6), mean m16 = sum x 16 / blocks, acc0 = -Kq m16;
                    -- the plate's contrast eases toward mid-grey by c = K6 min(m16, 64) / 64 (Q6): the tones
                    -- 3.5 +- 3.5 (1 - c / 2) and 3.5 +- 1.5 (1 - c / 2), rounded
                    when 320 => z_cw <= to_unsigned(128, 8) - resize(f_acc(19 downto 13), 8);
                    when 321 =>
                        v_e := shift_left(resize(z_cw, 11), 3) - resize(z_cw, 11);                         -- 7 w
                        z_e7 <= v_e(10 downto 7);
                        v_e := shift_left(resize(z_cw, 11), 1) + resize(z_cw, 11);                         -- 3 w
                        z_e3 <= v_e(9 downto 7);
                    when 322 =>
                        v_e := to_unsigned(8, 11) + resize(z_e7, 11); c_tL <= v_e(3 downto 1);
                        v_e := to_unsigned(8, 11) - resize(z_e7, 11); c_tK0 <= v_e(3 downto 1);
                        v_e := to_unsigned(8, 11) - resize(z_e3, 11); c_tK13 <= v_e(3 downto 1);
                        v_e := to_unsigned(8, 11) + resize(z_e3, 11); c_tK2 <= v_e(3 downto 1);
                    when 236 => c_Kq <= f_acc(19 downto 13);
                    when 264 => c_m16 <= f_acc(23 downto 16);
                    when 292 =>
                        z_acc <= -signed(resize(f_acc(16 downto 0), 18));
                        z_ti <= (others => '0'); z_trun <= '1';
                    when others => null;
                end case;
            end if;

            -- [A] sync delay and generated-avid shift registers (field_n is tied high by the core on every
            -- input, so it only gets a register)
            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_field_q <= data_in.field_n;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked start 3/4 clocks after the source's
    -- avid rise, field-latched width)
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
    -- [L] LINE ENGINE: the row's values are taken at the line start; the NEXT
    -- line's are stepped right after, in two clocks (step, then one tile back
    -- where the line crossed into the next row).  Line 0's come straight from
    -- the sequencer in the zone.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_y : unsigned(13 downto 0);
        variable v_v : signed(20 downto 0);
    begin
        if rising_edge(clk) then
            if s_zone = '1' then
                e_st <= "11";
                -- line 0, straight from the sequencer's loop (zc 208), then its ring distance
                if s_zc = 208 then
                    n_G <= z_l - c_voff; n_Yc <= z_pk - z_l; n_cy <= to_unsigned(0, 8) - z_kk; n_cyr <= (others => '0');
                    n_yq <= to_unsigned(1024, 13) + resize(s_ys(11 downto 1), 13);
                    n_row <= (others => '1');
                    n_first <= '1';
                end if;
                if s_zc = 209 then
                    n_dy <= signed(resize(n_cy & "0000", 12)) + 8 - signed(resize(c_Cy4, 12));
                end if;
            elsif g_start = '1' then
                v_v := n_G + c_voff;
                l_v2 <= v_v(16 downto 6);
                l_cy <= n_cy; l_cyr <= n_cyr;
                l_Yci <= n_Yc(20 downto 8);
                l_ady <= f_oabs(n_dy);
                l_row <= n_row; l_first <= n_first;
                e_st <= "00";
            elsif e_st = "00" then
                e_st <= "01";
                n_first <= '0';
                n_G <= n_G + signed(resize(s_ys, 21)); e_wa <= not n_G(20);
                v_y := resize(n_yq, 14) + resize(s_ys, 14);
                n_yq <= v_y(12 downto 0); e_wb <= v_y(13); l_rev <= v_y(13);
                l_av2 <= f_oabs(l_v2);
            elsif e_st = "01" then
                e_st <= "11";
                if e_wa = '1' then
                    n_G <= n_G - signed(resize(c_T, 21));
                    n_cy <= n_cy + 1; n_cyr <= n_cyr + 1;
                    n_Yc <= n_Yc + signed(resize(c_T, 21));
                    n_dy <= n_dy + 16;
                end if;
                if e_wb = '1' then n_row <= n_row + 1; end if;
            end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_u : signed(20 downto 0);
        variable v_fr : unsigned(7 downto 0);
        variable v_r9 : unsigned(9 downto 0);
        variable v_o : unsigned(8 downto 0);
        variable v_cb : unsigned(7 downto 0);
        variable v_bx : unsigned(5 downto 0);
        variable v_by : unsigned(4 downto 0);
        variable v_cl, v_ch, v_sl, v_sh : signed(4 downto 0);
        variable v_A, v_B : signed(4 downto 0);
        variable v_t : signed(4 downto 0);
        variable v_cf : unsigned(4 downto 0);
        variable v_g0, v_g1, v_g2, v_g3 : signed(15 downto 0);
        variable v_y11 : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: the beam.  b_F is the NEXT pixel's distance past the tile's far edge: when it is not negative
            -- the next pixel is in the next tile: one tile back, the tile index, its centre and ring distance on.
            if g_start = '1' then
                b_F <= c_F0; b_cx <= c_cx0; b_cxr <= (others => '0'); b_Xc <= c_Xc0; b_dx <= c_dx0;
            elsif b_F(20) = '0' then
                b_F <= b_F + c_Fw; b_cx <= b_cx + 1; b_cxr <= b_cxr + 1; b_Xc <= b_Xc + signed(resize(c_T, 21));
                b_dx <= b_dx + 16;
            else
                b_F <= b_F + c_Fs;
            end if;
            -- 2: local x (Q2); the plate's orientations; the wave and sweep indices; |dx|; the tile centre
            v_u := b_F + c_uoff;
            s2_u2 <= v_u(16 downto 6);
            s2_kc <= f_plate(c_pc, l_cy(1 downto 0), b_cx(1 downto 0));
            s2_kn <= f_plate(c_pn, l_cy(1 downto 0), b_cx(1 downto 0));
            s2_nab <= b_cx + l_cy;
            s2_nrel <= resize(b_cxr, 8) + resize(l_cyr, 8);
            s2_adx <= f_oabs(b_dx);
            s2_Xc <= b_Xc(20 downto 8);
            -- 3: the wave phase; the sweep; the plate step; the ring; |u|
            s3_w <= c_D10 - (s2_nab(5 downto 0) & "0000");
            s3_tt <= signed(resize(c_tau, 11)) - signed(resize(s2_nrel & "00", 11));
            s3_dl <= s2_kn - s2_kc; s3_kc <= s2_kc;
            s3_r <= resize(shift_right(resize(s2_adx, 12) + resize(l_ady, 12), 5), 6);
            s3_au <= f_oabs(s2_u2); s3_su <= s2_u2(10);
            s3_Xc <= s2_Xc;
            -- 4: the wave turn (rest, then a quarter in the last quarter of the period); the sweep clamped;
            -- the ring's lag (its own stage); the eighth
            v_fr := s3_w(7 downto 0);
            if v_fr(7 downto 6) = "11" then v_r9 := resize((resize(v_fr(5 downto 0), 7) + 1) & "00", 10);
            else v_r9 := (others => '0'); end if;
            s4_wt <= (s3_w(9 downto 8) & "00000000") + v_r9;
            if s3_tt(10) = '1' then s4_tt <= (others => '0');
            elsif s3_tt > 256 then s4_tt <= to_unsigned(256, 9);
            else s4_tt <= unsigned(s3_tt(8 downto 0)); end if;
            s4_br <= c_B12 * s3_r;
            if s3_au >= l_av2 then s4_big <= '1'; else s4_big <= '0'; end if;
            s4_su <= s3_su; s4_dl <= s3_dl; s4_kc <= s3_kc; s4_Xc <= s3_Xc;
            -- 5: the plate-change turn (+1, +2 or -1 quarter x progress); the ring turn; the anchor offsets
            case to_integer(s4_dl) is
                when 1      => s5_pt <= resize(s4_tt, 10);
                when 2      => s5_pt <= resize(s4_tt & '0', 10);
                when 3      => s5_pt <= to_unsigned(0, 10) - resize(s4_tt, 10);
                when others => s5_pt <= (others => '0');
            end case;
            s5_t12 <= c_A12 - s4_br(9 downto 0);
            s5_wt <= s4_wt; s5_kc <= s4_kc;
            if s4_big = '1' then s5_ox <= c_T3i; s5_oy <= c_T6i; else s5_ox <= c_T6i; s5_oy <= c_T3i; end if;
            s5_su <= s4_su; s5_Xc <= s4_Xc;
            -- 6: the angle in two halves; the eighth's anchor (integer virtual px, +960 / +512)
            s6_a1 <= s5_pt + (s5_kc & "10000000");
            s6_a2 <= s5_wt + s5_t12;
            s6_Xa <= f_as(s5_Xc, signed(resize(s5_ox, 13)), s5_su);
            s6_Ya <= f_as(l_Yci, signed(resize(s5_oy, 13)), l_v2(10));
            -- 7: the angle (the cos / sin address); the grid address (block of the anchor, clamped)
            s7_al <= s6_a1 + s6_a2;
            v_cb := unsigned(s6_Xa(12 downto 5));
            if s6_Xa(12) = '1' or v_cb < c_bxlo then v_bx := c_bxlo;
            elsif v_cb > c_bxhi then v_bx := c_bxhi;
            else v_bx := v_cb(5 downto 0); end if;
            if s6_Ya(12) = '1' then v_by := (others => '0');
            elsif s6_Ya(11 downto 10) /= "00" then v_by := (others => '1');
            else v_by := unsigned(s6_Ya(9 downto 5)); end if;
            s7_ga <= (not s_bank) & v_by & v_bx;
            -- 8: the table and the grid (their own registers); 9: fabric registers
            s8_q <= s7_al(9 downto 8);
            s9_q <= s8_q;
            s9_c0 <= cs_q(13 downto 8); s9_s0 <= cs_q(5 downto 0);
            -- 10: the quadrant turns (cos, sin); the camera step of the eighth
            case to_integer(s9_q) is
                when 0 => s10_c <= signed(resize(s9_c0, 7));            s10_s <= signed(resize(s9_s0, 7));
                when 1 => s10_c <= -signed(resize(s9_s0, 7));           s10_s <= signed(resize(s9_c0, 7));
                when 2 => s10_c <= -signed(resize(s9_c0, 7));           s10_s <= -signed(resize(s9_s0, 7));
                when others => s10_c <= signed(resize(s9_s0, 7));       s10_s <= -signed(resize(s9_c0, 7));
            end case;
            s10_q <= s9_q;
            s10_st <= signed(tb_q);
            -- 11: the four products in halves (low 3 bits, high 4 bits of each coefficient)
            v_cl := signed(resize(unsigned(s10_c(2 downto 0)), 5)); v_ch := resize(s10_c(6 downto 3), 5);
            v_sl := signed(resize(unsigned(s10_s(2 downto 0)), 5)); v_sh := resize(s10_s(6 downto 3), 5);
            s11_uc_l <= resize(s_u2d(10) * v_cl, 16); s11_uc_h <= resize(s_u2d(10) * v_ch, 16);
            s11_us_l <= resize(s_u2d(10) * v_sl, 16); s11_us_h <= resize(s_u2d(10) * v_sh, 16);
            s11_vc_l <= resize(l_v2 * v_cl, 16);      s11_vc_h <= resize(l_v2 * v_ch, 16);
            s11_vs_l <= resize(l_v2 * v_sl, 16);      s11_vs_h <= resize(l_v2 * v_sh, 16);
            -- 11 .. 15: the Fine seams: d = half line - 4 (half tile - max(|u|, |v|)), saturated
            s11_au <= f_oabs(s_u2d(10));
            if s11_au > l_av2 then s12_sm <= signed(resize(c_T2h, 11)) - signed(resize(s11_au, 11));
            else s12_sm <= signed(resize(c_T2h, 11)) - signed(resize(l_av2, 11)); end if;
            s13_ds <= signed(resize(c_hw4, 13)) - shift_left(resize(s12_sm, 13), 2);
            s14_sss <= f_sat(s13_ds); s15_sss <= s14_sss;
            -- 12: the products
            s12_uc <= resize(s11_uc_l, 19) + shift_left(resize(s11_uc_h, 19), 3);
            s12_vs <= resize(s11_vs_l, 19) + shift_left(resize(s11_vs_h, 19), 3);
            s12_vc <= resize(s11_vc_l, 19) + shift_left(resize(s11_vc_h, 19), 3);
            s12_us <= resize(s11_us_l, 19) + shift_left(resize(s11_us_h, 19), 3);
            -- 13: the split distances, Q4
            s13_e1 <= resize(shift_right(s12_uc + s12_vs, 4), 16);
            s13_e2 <= resize(shift_right(s12_vc - s12_us, 4), 16);
            -- 14: magnitudes and the sign agreement
            s14_a1 <= f_oabs(s13_e1); s14_a2 <= f_oabs(s13_e2);
            s14_same <= s13_e1(15) xnor s13_e2(15);
            s14_e1 <= s13_e1;
            -- 15: the quarter split's distance; the Fine lines' and seams' distances
            if s14_a1 < s14_a2 then s15_m <= s14_a1; else s15_m <= s14_a2; end if;
            if s14_a1(14 downto 8) /= 0 then s15_d1 <= signed(resize(c_hw4, 10)) - 255;
            else s15_d1 <= signed(resize(c_hw4, 10)) - signed(resize(s14_a1(7 downto 0), 10)); end if;
            if s14_a2(14 downto 8) /= 0 then s15_d2 <= signed(resize(c_hw4, 10)) - 255;
            else s15_d2 <= signed(resize(c_hw4, 10)) - signed(resize(s14_a2(7 downto 0), 10)); end if;
            s15_same <= s14_same; s15_e1 <= s14_e1;
            -- 16: the region's signed distance; saturate everything
            if s_quar = '1' then
                if s15_same = '1' then s16_dss <= f_sat(signed(resize(s15_m, 16)));
                else s16_dss <= f_sat(not signed(resize(s15_m, 16))); end if;
            else
                s16_dss <= f_sat(s15_e1);
            end if;
            s16_l1s <= f_sat(s15_d1); s16_l2s <= f_sat(s15_d2); s16_sss <= s15_sss;
            -- 17: coverages
            s17_cov <= f_cv(s16_dss, s_xs);
            s17_cl1 <= f_cv(s16_l1s, s_xs); s17_cl2 <= f_cv(s16_l2s, s_xs); s17_cs <= f_cv(s16_sss, s_xs);
            -- 18: the two tones (levels 0 .. 7) and the coverage between them
            v_t := resize(s_std(17), 5);
            if s_fine = '1' then
                v_cf := s17_cl1;
                if s_quar = '1' and s17_cl2 > v_cf then v_cf := s17_cl2; end if;
                if s_ink = '1' then
                    if v_t >= 1 then v_A := to_signed(7, 5); v_B := to_signed(0, 5);
                    else v_A := to_signed(0, 5); v_B := to_signed(7, 5); end if;
                else
                    if ("00" & s17_cs(4 downto 2)) > v_cf then v_cf := "00" & s17_cs(4 downto 2); end if;
                    if v_t(4) = '1' then v_A := (others => '0');
                    elsif v_t > 3 then v_A := to_signed(3, 5);
                    else v_A := v_t; end if;
                    v_B := to_signed(7, 5);
                end if;
            else
                v_cf := s17_cov;
                if s_ink = '1' then
                    if v_t >= 1 then v_A := to_signed(7, 5); else v_A := to_signed(0, 5); end if;
                    if v_t <= -1 then v_B := to_signed(0, 5); else v_B := to_signed(7, 5); end if;
                else
                    case to_integer(s_qd(17)) is
                        when 0      => v_A := v_t + signed(resize(c_tK0, 5));
                        when 2      => v_A := v_t + signed(resize(c_tK2, 5));
                        when others => v_A := v_t + signed(resize(c_tK13, 5));
                    end case;
                    if v_A(4) = '1' then v_A := (others => '0');
                    elsif v_A > 7 then v_A := to_signed(7, 5); end if;
                    v_B := v_t + signed(resize(c_tL, 5));
                    if v_B(4) = '1' then v_B := (others => '0');
                    elsif v_B > 7 then v_B := to_signed(7, 5); end if;
                end if;
            end if;
            s18_A <= unsigned(v_A(2 downto 0));
            s18_dl <= resize(v_B - v_A, 4);
            s18_cf <= v_cf;
            -- 19: the dark tone's luma and the luma difference
            s19_Ay <= f_lev(s18_A); s19_dY <= f_ld(s18_dl); s19_cf <= s18_cf;
            -- 20, 21: difference x coverage (0 .. 16) as gated shifts, / 16
            v_g0 := (others => '0'); v_g1 := (others => '0'); v_g2 := (others => '0'); v_g3 := (others => '0');
            if s19_cf(0) = '1' then v_g0 := resize(s19_dY, 16); end if;
            if s19_cf(1) = '1' then v_g1 := shift_left(resize(s19_dY, 16), 1); end if;
            if s19_cf(2) = '1' then v_g2 := shift_left(resize(s19_dY, 16), 2); end if;
            if s19_cf(3) = '1' then v_g3 := shift_left(resize(s19_dY, 16), 3); end if;
            if s19_cf(4) = '1' then v_g3 := shift_left(resize(s19_dY, 16), 4); end if;
            s20_pa <= v_g0 + v_g1; s20_pb <= v_g2 + v_g3; s20_Ay <= s19_Ay;
            s21_pr <= s20_pa + s20_pb; s21_Ay <= s20_Ay;
            -- 22: the luma
            v_y11 := signed(resize(s21_Ay, 11)) + resize(shift_right(s21_pr, 4), 11);
            s22_y <= unsigned(v_y11(9 downto 0));

            -- delays
            s_u2d(3) <= s2_u2;
            for i in 4 to 10 loop s_u2d(i) <= s_u2d(i - 1); end loop;
            s_qd(11) <= s10_q;
            for i in 12 to 17 loop s_qd(i) <= s_qd(i - 1); end loop;
            s_std(11) <= s10_st;
            for i in 12 to 17 loop s_std(i) <= s_std(i - 1); end loop;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [D] SOURCE FIELD: luma (or the Osc lattice, doubled) -> box of 32 samples,
    -- edge-replicated and reloaded at every line start -> at each 32-virtual-px
    -- block's last pixel a vertical one-pole per block column (reloaded on the
    -- field's first line) -> on each block row's last line its top four bits go
    -- into the grid bank being written (and into the field's level sum).  The
    -- pixel path reads the other bank.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_tap : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_u : signed(12 downto 0);
        variable v_q : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- oscillator: 2-D triangle lattice, 640 x 540 virtual px, drifting; both phases restart from this
            -- field's drift in the zone (riley's lattice carried the last field's x drift on line 0)
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);                                      -- ot * 128
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' and data_in.avid = '0' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5);   -- ot * 96
            end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s - shift_right(v_s, 3);

            -- the source sample: (luma >> 2) - 16, or the lattice at twice the level
            v_l := unsigned(data_in.y(9 downto 2));
            if s_src = '1' then
                if s_osum(7) = '1' then s_l8 <= (others => '1'); else s_l8 <= s_osum(6 downto 0) & '0'; end if;
            elsif v_l > 16 then s_l8 <= v_l - 16;
            else s_l8 <= (others => '0'); end if;
            s_sv <= data_in.avid; s_svd <= s_sv;

            -- box: sum of the last 32 samples; the samples before the line start count as the first one
            if s_sv = '1' then bx_wp <= bx_wp + 1; bx_rp <= bx_rp + 1;
            else bx_wp <= (others => '0'); bx_rp <= to_unsigned(225, 8); end if;
            if s_bcnt(5) = '0' then v_tap := s_sfirst; else v_tap := bx_q; end if;
            if s_sv = '1' and s_svd = '0' then
                s_sfirst <= s_l8;
                s_bsum <= s_l8 & "00000";
                s_bcnt <= to_unsigned(1, 6);
            elsif s_sv = '1' then
                s_bsum <= s_bsum + s_l8 - v_tap;
                if s_bcnt(5) = '0' then s_bcnt <= s_bcnt + 1; end if;
            end if;

            -- block columns: k_n is the next sample's phase in its block (bit 7: it starts a new block, so
            -- this sample is the block's last)
            k_ev <= '0';
            if s_sv = '0' then
                k_n <= c_kn0; k_col <= c_col0;
            elsif k_n(7) = '1' then
                k_n <= resize(k_n(6 downto 0), 8) + resize(s_xs & '0', 8);
                k_ev <= '1'; k_evc <= k_col; k_col <= k_col + 1;
            else
                k_n <= k_n + resize(s_xs & '0', 8);
            end if;

            -- the one-pole at the block's last pixel: q += (box - q) >> sh, Q8.4 (first line: q = box)
            s_eb <= s_bsum(12 downto 5); s_eq <= st_q(11 downto 0);
            e_v <= k_ev; e_col <= k_evc;
            v_d := signed(resize(s_eb & "0000", 13)) - signed(resize(s_eq, 13));
            if s_ish3 = '1' then v_u := shift_right(v_d, 3); else v_u := shift_right(v_d, 2); end if;
            if l_first = '1' then v_q := s_eb & "0000";
            else v_q := unsigned(signed(s_eq) + v_u(11 downto 0)); end if;
            st_wd <= resize(v_q, 16); st_wa <= e_col; st_we <= e_v;
            gr_wd <= v_q(11 downto 8);
            gr_wa <= s_bank & l_row(4 downto 0) & e_col;
            if e_v = '1' and l_rev = '1' and l_row(6 downto 5) = "00" then gr_we <= '1'; else gr_we <= '0'; end if;
            -- the level sum of the bank being written (taken and cleared at the zone start)
            if s_zgo = '1' then s_gsum <= (others => '0');
            elsif gr_we = '1' then s_gsum <= s_gsum + gr_wd; end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [F] OUTPUT CONDITIONING: black outside pixels 0 .. W + 1 (23), luma
    -- [1 2 1] / 4 (26, 27), 13/16 toward black (28), blanking gate (29).
    -- Chroma is 512 on every pixel.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_gav_sr(20) = '1' or s_gav_sr(22) = '1' then s23_y <= s22_y; else s23_y <= to_unsigned(64, 10); end if;
            s24_y <= s23_y; s25_y <= s24_y;
            s26_ya <= resize(s23_y, 12) + resize(s25_y, 12) + 2;
            s26_yb <= s24_y;
            v_y := s26_ya + shift_left(resize(s26_yb, 12), 1);
            s27_y <= v_y(11 downto 2);
            if s27_y > 64 then v_dl := s27_y - 64; else v_dl := (others => '0'); end if;
            s28_y <= s27_y - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            if s_gav_sr(C_LAT - 2) = '1' then s29_y <= s28_y; else s29_y <= to_unsigned(64, 10); end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s29_y);
    data_out.u       <= std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(to_unsigned(512, 10));
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_q;
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture truchet;
