-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Cairo v0.1.0 -- Straightedge.  The Cairo pentagonal tiling (the paving of Cairo's streets, the dual of the
-- snub square tiling) and its continuous family of type-4 pentagons (two right angles), as in Escher's pentagon
-- studies.  Every edge on the screen is a straight line.
--
--   a square grid of pitch P turned by the Rotate angle; cell (i, j), local (u, v) from the cell centre;
--   every square holds a segment of length s P through its centre, along u when i + j is even and along v
--   when it is odd, whose ends join the square's corners.  A pentagon = one half-square trapezoid + the
--   neighbouring square's triangle; the two pentagons sharing a segment form an elongated hexagon, and the
--   hexagons run in two perpendicular families (the woven basket).
--   With A = |u|, B = |v| (swapped in odd squares):  D = A - s P / 2 - w B  (w = 1 - s; D > 0: a triangle)
--                                                     E = (1 + w) P / 2 - w A - B  (the corner cross lines)
--   inset distance = min over the owner's edges:  triangle  min(D, E) - hw g;   trapezoid  min(B - hw, -D - hw g,
--   E - hw g), g = sqrt(1 + w^2) (the slant forms are unnormalised: exact zero sets, slope g).
--   s = 0: squares turned 45 degrees;  s = (sqrt 7 - 1) / 3: the equilateral Cairo tiling;  s = 1: the
--   rectangle basketweave.  Every s in between tiles the plane exactly.
--
--   K1  X       pan along the lattice's u axis, +-1.5 cells        K2  Y   the same along v
--   K3  Scale   grid pitch 64 .. 724 virtual px (exponential)
--   K4  Rotate  the paving's angle, a full turn (centre = upright)
--   K5  Drift   the paving slides along its diagonal (wraps at exactly one period) and the shape breathes
--               +-0.07 about the Form setting; centre +-24 = still; 2^-11 .. 2^-3 period per field
--   K6  Camera  each pentagon reads the luma at its own anchor (the midpoint of its trapezoid's grid edge) from
--               a 32-virtual-px grid of the last field and steps its flat tone toward it.  Default 100 %
--   S7  Glide   Off = the knobs act this field;  On = 1/16 of the gap per field (Drift speed 1/8)
--   S8  Colour  Four (a grey per orientation) / Two (the hexagon families: the basket weave)
--   S9  Tone    Grey (flat grey steps) / Ink (black and white; the seams invert over black pentagons)
--   S10 Weight  Bold (filled pentagons, thin black seams) / Fine (each pentagon's outline, P / 16 wide)
--   S11 Source  Video / Osc (the shell's drifting triangle lattice at twice the camera level)
--   P12 Form    the shape s: 0 % squares, 50 % the equilateral Cairo tiling (a detent), 100 % basketweave
--
-- No multiplier in the pixel path.  The beam runs lead-and-wrap accumulators for u and v (Q12) and for w u and
-- w v (pre-scaled), the square's centre on the screen (exact integer cell steps, so every pixel of a pentagon
-- finds the same anchor) and the parity; the line engine keeps the same values for each line's first pixel.
-- All coefficients come once per field from one serial multiplier and a sin table.
--
-- Sections (the integer model .straightedge_work/rb_cairo/imodel.py mirrors each one):
--   [A] TIMING AND VIRTUAL COORDINATES   timing-ID steps, vblank zone, width, generated avid, sync delay
--   [B] CONTROLS                         +-1 hold, shared glide (S7), switches, Drift speed glide
--   [C] FIELD SEQUENCER                  one serial multiplier: scale, angle, shape, increments, wraps, the
--                                        line-0 state, the camera mix and its table
--   [L] LINE ENGINE                      each line's first-pixel state; the block rows of the camera grid
--   [P] PIXEL PATH                       accumulators -> (u, v) -> D, E, B -> inset distance, owner, anchor ->
--                                        grid -> tone -> coverage
--   [D] SOURCE FIELD                     luma (or Osc) -> 16-px box -> vertical one-pole per block column ->
--                                        4-bit grid (32 virtual px blocks), two banks ping-ponged per field;
--                                        the mean of its centre 32 x 32 blocks
--   [F] OUTPUT CONDITIONING              luma [1 2 1] / 4, 13/16 toward black, blanking gate; U = V = 512
--
-- Stage numbering: a register "at stage S" holds pixel n at T + S + n (T = the g_start clock).  Pixels
-- 0 .. W + 1 are rendered; output column j is the [1 2 1] filter over pixels j .. j + 2 and lands on screen
-- column j + 4 (the generated avid starts 4 clocks after the delayed source avid), so pixel m sits at screen
-- column m + 3.  One latency (24) in every mode.
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.cairo_pkg.all;
use work.all;

architecture cairo of program_top is
    constant C_LAT : integer := 24;   -- = processing_delay_clks

    -- TOML defaults: the glides start there
    constant C_DEF_K1  : integer := 512;
    constant C_DEF_K2  : integer := 512;
    constant C_DEF_K3  : integer := 250;
    constant C_DEF_K4  : integer := 546;
    constant C_DEF_K5  : integer := 680;
    constant C_DEF_K6  : integer := 1023;
    constant C_DEF_P12 : integer := 512;
    constant C_SCQ     : integer := 2247;    -- (sqrt 7 - 1) / 3, Q12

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
    -- the smaller of two signed values
    function f_min(a, b : signed) return signed is
    begin
        if a < b then return a; else return b; end if;
    end function;

    -- the base tone of label l (already turned by the quadrant): Four 15, 10, 7, 4; Two 14, 5, 14, 5
    function f_btone(l : unsigned(1 downto 0); two : std_logic) return unsigned is
    begin
        if two = '1' then
            if l(0) = '0' then return to_unsigned(14, 4); else return to_unsigned(5, 4); end if;
        end if;
        case to_integer(l) is
            when 0      => return to_unsigned(15, 4);
            when 1      => return to_unsigned(10, 4);
            when 2      => return to_unsigned(7, 4);
            when others => return to_unsigned(4, 4);
        end case;
    end function;

    -- the Form slope of the half the slider is in
    function f_ksh(hi : std_logic) return unsigned is
    begin
        if hi = '1' then return to_unsigned(1912, 22); else return to_unsigned(2320, 22); end if;
    end function;
    -- the camera's presence: min(256, mean), mean = the grid's centre sum / 1024 in Q6 levels
    function f_m1(m : unsigned(13 downto 0)) return unsigned is
    begin
        if m(13 downto 12) /= "00" then return to_unsigned(256, 9); else return m(12 downto 4); end if;
    end function;
    -- pixel 0's x from the screen centre (Q8 virtual px) and on the canvas (Q3), by the x step
    function f_x0(xs : unsigned(2 downto 0)) return signed is
    begin
        case to_integer(xs) is
            when 4      => return to_signed(-182528, 21);
            when 3      => return to_signed(-244416, 21);
            when others => return to_signed(-244864, 21);
        end case;
    end function;
    function f_xa0(xs : unsigned(2 downto 0)) return signed is
    begin
        case to_integer(xs) is
            when 4      => return to_signed(1976, 16);
            when 3      => return to_signed(42, 16);
            when others => return to_signed(28, 16);
        end case;
    end function;

    -- the Osc lattice's line step, ys * 121 / 256, by the timing ID (as f_vstep_y)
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

    attribute no_rw_check : boolean;
    attribute keep : boolean;

    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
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
    signal h_4 : unsigned(9 downto 0) := to_unsigned(C_DEF_K4, 10);
    signal h_5 : unsigned(9 downto 0) := to_unsigned(C_DEF_K5, 10);
    signal h_6 : unsigned(9 downto 0) := to_unsigned(C_DEF_K6, 10);
    signal h_p : unsigned(9 downto 0) := to_unsigned(C_DEF_P12, 10);
    signal g_1 : unsigned(12 downto 0) := to_unsigned(C_DEF_K1 * 8, 13);
    signal g_2 : unsigned(12 downto 0) := to_unsigned(C_DEF_K2 * 8, 13);
    signal g_3 : unsigned(12 downto 0) := to_unsigned(C_DEF_K3 * 8, 13);
    signal g_4 : unsigned(12 downto 0) := to_unsigned(C_DEF_K4 * 8, 13);
    signal g_6 : unsigned(12 downto 0) := to_unsigned(C_DEF_K6 * 8, 13);
    signal g_p : unsigned(12 downto 0) := to_unsigned(C_DEF_P12 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(13 downto 0) := (others => '0');
    signal s_gr, s_gh : unsigned(9 downto 0) := (others => '0');
    signal z_gp, z_gc : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_glide : std_logic := '1';
    signal s_two, s_ink, s_fine, s_src : std_logic := '0';
    signal s_ish2 : std_logic := '1';                              -- the vertical one-pole's shift: 2 (else 1)
    signal s_bank : std_logic := '0';                              -- the grid bank written this field
    signal s_vtg, s_vdd : signed(16 downto 0) := (others => '0');
    signal s_vgs : signed(16 downto 0) := to_signed((C_DEF_K5 - 512) * 64, 17);   -- Drift speed glide, Q6

    -- ROM: 2^(i/256), sin, sqrt(1 + w^2)
    signal r_ex_a : unsigned(9 downto 0) := (others => '0');
    signal r_ex_q, r_exf : unsigned(15 downto 0) := (others => '0');

    -- [C] the serial MAC and the sequencer's scratch
    signal f_a, f_acc : unsigned(41 downto 0) := (others => '0');
    signal f_b : unsigned(21 downto 0) := (others => '0');
    signal f_sub : std_logic := '0';
    signal z_fai, z_fbi : unsigned(4 downto 0) := (others => '0');   -- the slot's operand sources (registered)
    signal z_kp, z_sbs : std_logic := '0';                          -- the slot keeps the sum / subtracts
    signal z_k   : unsigned(6 downto 0) := (others => '0');         -- the slot counter (slot k + 1 next)
    signal z_c24 : unsigned(4 downto 0) := (others => '0');
    signal z_run : std_logic := '0';
    signal z_fr8 : unsigned(3 downto 0) := (others => '0');         -- 8 - the angle's interpolation fraction
    signal z_m1  : unsigned(8 downto 0) := (others => '0');         -- min(256, mean)
    signal z_pre, z_ld : std_logic := '0';
    signal z_av  : unsigned(9 downto 0) := (others => '0');
    signal z_vz, z_vn : std_logic := '1';
    signal z_ls  : unsigned(9 downto 0) := (others => '0');
    signal z_spd : unsigned(13 downto 0) := (others => '0');
    signal z_ssh : unsigned(2 downto 0) := (others => '0');
    signal z_D   : unsigned(19 downto 0) := (others => '0');       -- Drift: 2^20 = one period
    signal z_oct : unsigned(9 downto 0) := (others => '0');
    signal z_A   : unsigned(12 downto 0) := (others => '0');       -- the angle: quadrant (12, 11), fold (10 .. 0)
    signal z_br  : signed(10 downto 0) := (others => '0');
    signal z_gpx : unsigned(12 downto 0) := (others => '0');
    signal z_ghi, z_glo : std_logic := '0';
    signal z_s   : unsigned(12 downto 0) := (others => '0');
    signal z_sb1 : signed(14 downto 0) := (others => '0');
    signal z_gq  : unsigned(12 downto 0) := (others => '0');       -- the pan knob of the axis being built
    signal z_r   : signed(27 downto 0) := (others => '0');         -- the reduction register (u, then v)
    signal z_u0  : signed(23 downto 0) := (others => '0');
    signal z_lp, z_pi : std_logic := '0';
    signal z_pr  : unsigned(12 downto 0) := (others => '0');
    signal z_gmm : unsigned(11 downto 0) := (others => '0');
    signal z_x0c : signed(11 downto 0) := (others => '0');
    signal z_a12 : unsigned(12 downto 0) := (others => '0');
    signal z_oma : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal z_ymax : unsigned(7 downto 0) := (others => '0');
    signal z_Bq  : unsigned(3 downto 0) := (others => '0');
    signal z_y0  : signed(20 downto 0) := (others => '0');         -- line 0 from the screen centre, Q8

    -- [C] per-field constants
    signal c_P9  : unsigned(18 downto 0) := to_unsigned(65536, 19);   -- grid pitch, Q9 virtual px
    signal c_Sp, c_Cp : unsigned(15 downto 0) := (others => '0');  -- sin, cos of the folded angle, Q15
    signal c_sb  : unsigned(12 downto 0) := to_unsigned(C_SCQ, 13);   -- shape s, Q12
    signal c_w   : unsigned(12 downto 0) := to_unsigned(4096 - C_SCQ, 13);
    signal c_h4, c_c4 : unsigned(13 downto 0) := (others => '0'); -- s P / 2, P - s P / 2, Q4
    signal c_hwg : unsigned(6 downto 0) := to_unsigned(40, 7);     -- seam half width x g, Q4
    signal c_bo  : signed(7 downto 0) := (others => '0');
    signal c_lw  : unsigned(9 downto 0) := to_unsigned(48, 10);    -- Fine outline width, Q4
    signal c_wP  : unsigned(21 downto 0) := (others => '0');       -- w P, Q12
    signal c_dU, c_dV, c_wdU, c_wdV : signed(15 downto 0) := (others => '0');   -- pixel steps, Q12
    signal c_lU, c_lV, c_wlU, c_wlV : signed(16 downto 0) := (others => '0');   -- line steps
    signal c_KUw, c_KVw : signed(23 downto 0) := (others => '0');             -- the steps across a wrap
    signal c_KWUw, c_KWVw : signed(21 downto 0) := (others => '0');
    signal c_OFFu, c_OFFv : signed(15 downto 0) := (others => '0');           -- lead offsets (Q4)
    signal c_hc, c_hs : unsigned(11 downto 0) := (others => '0');  -- half pitch x cos, x sin, Q3
    signal c_CX11, c_CY11 : signed(15 downto 0) := (others => '0');
    signal c_bxlo : unsigned(5 downto 0) := (others => '0');
    signal c_bxhi : unsigned(5 downto 0) := to_unsigned(59, 6);
    signal c_kn0 : unsigned(7 downto 0) := to_unsigned(6, 8);      -- the source's second sample's block phase
    signal c_col0 : unsigned(5 downto 0) := (others => '0');
    type t_bc is array (0 to 3) of unsigned(7 downto 0);
    signal c_bc  : t_bc := (to_unsigned(240, 8), to_unsigned(160, 8), to_unsigned(112, 8), to_unsigned(64, 8));

    -- [C] the camera tone table (16 levels, Q4.4), filled in the zone
    type t_tb is array (0 to 255) of unsigned(7 downto 0);
    signal tb_ram : t_tb := (others => (others => '0'));
    attribute no_rw_check of tb_ram : signal is true;
    signal tb_q, tb_wd : unsigned(7 downto 0) := (others => '0');
    signal tb_wa : unsigned(3 downto 0) := (others => '0');
    signal tb_we : std_logic := '0';
    signal t_i   : unsigned(4 downto 0) := (others => '0');

    -- [L] line engine: one shared adder, two clocks per operation (operands, then the sum)
    signal e_st  : unsigned(4 downto 0) := (others => '1');
    signal e_wa, e_wb, e_sb : std_logic := '0';
    signal e_A, e_B : signed(24 downto 0) := (others => '0');
    signal n_Fu, n_Fv : signed(23 downto 0) := (others => '0');
    signal n_wu, n_wv : signed(21 downto 0) := (others => '0');
    signal n_cx, n_cy : signed(15 downto 0) := (others => '0');
    signal n_par : std_logic := '0';
    signal n_first, l_first, l_rev : std_logic := '0';
    signal n_yq  : unsigned(12 downto 0) := (others => '0');
    signal n_row, l_row : unsigned(6 downto 0) := (others => '0');

    -- [P] pixel path
    signal b_Fu, b_Fv : signed(23 downto 0) := (others => '0');
    signal b_wu, b_wv : signed(21 downto 0) := (others => '0');
    signal b_cx, b_cy : signed(15 downto 0) := (others => '0');
    signal b_par : std_logic := '0';
    -- the square's centre waits in a block-RAM ring until the owner is known (stage 2 in, stage 6 out)
    type t_dl is array (0 to 255) of unsigned(31 downto 0);
    signal dl_ram : t_dl := (others => (others => '0'));
    attribute no_rw_check of dl_ram : signal is true;
    signal dl_q : unsigned(31 downto 0) := (others => '0');
    signal dl_wp : unsigned(7 downto 0) := (others => '0');
    signal dl_rp : unsigned(7 downto 0) := to_unsigned(253, 8);
    signal s2_u, s2_v, s2_wu, s2_wv : signed(13 downto 0) := (others => '0');
    signal s2_par, s3_par, s4_par, s5_par : std_logic := '0';
    signal s6_cx, s6_cy : signed(15 downto 0) := (others => '0');
    signal s3_A, s3_B, s3_WA, s3_WB : unsigned(12 downto 0) := (others => '0');
    signal s3_su, s3_sv, s4_su, s4_sv, s5_su, s5_sv : std_logic := '0';
    signal s4_P1, s4_Q1, s4_tB : signed(14 downto 0) := (others => '0');
    signal s5_D, s5_E, s5_tB : signed(14 downto 0) := (others => '0');
    signal s6_tri : std_logic := '0';
    signal s6_Dm, s6_E, s6_tB : signed(14 downto 0) := (others => '0');
    signal s6_lab : unsigned(1 downto 0) := (others => '0');
    signal s6_xsel, s6_xsub, s6_ysub : std_logic := '0';
    signal s7_m1, s7_tE, s8_t : signed(14 downto 0) := (others => '0');
    signal s7_ax, s7_ay : signed(15 downto 0) := (others => '0');
    signal s8_ga : unsigned(11 downto 0) := (others => '0');
    signal s9_ts : signed(6 downto 0) := (others => '0');
    signal s9_t2 : signed(14 downto 0) := (others => '0');
    signal s10_t2s : signed(6 downto 0) := (others => '0');
    signal s10_L : unsigned(3 downto 0) := (others => '0');
    type t_cov is array (natural range <>) of unsigned(4 downto 0);
    signal s_c1 : t_cov(10 to 14) := (others => (others => '0'));
    signal s_c2 : t_cov(11 to 14) := (others => (others => '0'));
    type t_lab is array (natural range <>) of unsigned(1 downto 0);
    signal s_lab : t_lab(7 to 12) := (others => (others => '0'));
    signal s12_ct : unsigned(7 downto 0) := (others => '0');
    signal s13_T8 : unsigned(8 downto 0) := (others => '0');
    signal s14_T  : unsigned(3 downto 0) := (others => '0');
    signal s15_yt : unsigned(9 downto 0) := (others => '0');
    signal s15_cv : unsigned(4 downto 0) := (others => '0');
    signal s16_y, s17_y, s18_s : unsigned(9 downto 0) := (others => '0');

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
    signal s_bcnt : unsigned(4 downto 0) := (others => '0');
    signal s_bsum : unsigned(11 downto 0) := (others => '0');
    -- block columns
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
    signal gr_q, gr_wd : unsigned(3 downto 0) := (others => '0');
    signal gr_wa : unsigned(11 downto 0) := (others => '0');
    signal gr_we, gr_mi : std_logic := '0';
    -- the grid's sum over its centre 32 x 32 blocks (this field, and the last field's)
    signal m_acc, m_lat : unsigned(13 downto 0) := (others => '0');

    -- [F] output conditioning
    signal s19_y, s20_y, s21_y, s22_yb : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s22_ya : unsigned(11 downto 0) := (others => '0');
    signal s23_y, s24_y, s25_y : unsigned(9 downto 0) := to_unsigned(64, 10);

begin

    ---------------------------------------------------------------------------
    -- ROM and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q <= C_CA_ROM(to_integer(r_ex_a));
            r_exf  <= r_ex_q;
        end if;
    end process p_rom;

    -- box delay: read 16 samples behind the write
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

    -- the grid: the pixel path reads the bank written last field, the source writes the other
    p_grram : process(clk)
    begin
        if rising_edge(clk) then
            gr_q <= gr_ram(to_integer(s8_ga));
            if gr_we = '1' then gr_ram(to_integer(gr_wa)) <= gr_wd; end if;
        end if;
    end process p_grram;

    -- the centre ring: written every clock at stage 2, read three slots behind (never the slot being written)
    p_dlram : process(clk)
    begin
        if rising_edge(clk) then
            dl_q <= dl_ram(to_integer(dl_rp));
            dl_ram(to_integer(dl_wp)) <= unsigned(b_cx) & unsigned(b_cy);
        end if;
    end process p_dlram;

    -- camera tone table: written in the zone only
    p_tbram : process(clk)
    begin
        if rising_edge(clk) then
            tb_q <= tb_ram(to_integer(resize(s10_L, 8)));
            if tb_we = '1' then tb_ram(to_integer(resize(tb_wa, 8))) <= tb_wd; end if;
        end if;
    end process p_tbram;

    ---------------------------------------------------------------------------
    -- [A] TIMING AND VIRTUAL COORDINATES + [B] CONTROLS + [C] the per-field
    -- sequencer (one small operation per zone clock; the zone is quasi-static
    -- but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_d  : signed(10 downto 0);
        variable v_v  : signed(10 downto 0);
        variable v_n11 : signed(10 downto 0);
        variable v_g  : unsigned(16 downto 0);
        variable v_sum : unsigned(9 downto 0);
        variable v_t  : signed(25 downto 0);
        variable v_r  : signed(27 downto 0);
        variable v_fa : unsigned(23 downto 0);
        variable v_sx : std_logic;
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
            elsif s_zc /= 4095 then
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
                s_two   <= registers_in(6)(1);
                s_ink   <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                s_bank  <= not s_bank;
                z_y0 <= signed(resize(s_ys(11 downto 1), 21)) - 138240;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                                   c_bxlo <= to_unsigned(7, 6); c_bxhi <= to_unsigned(51, 6); c_col0 <= to_unsigned(7, 6);
                                   c_kn0 <= to_unsigned(68 + 8, 8);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                                   c_bxlo <= to_unsigned(0, 6); c_bxhi <= to_unsigned(59, 6); c_col0 <= to_unsigned(0, 6);
                                   c_kn0 <= to_unsigned(3 + 6, 8);
                    when others => s_oxs <= to_unsigned(102, 9);
                                   c_bxlo <= to_unsigned(0, 6); c_bxhi <= to_unsigned(59, 6); c_col0 <= to_unsigned(0, 6);
                                   c_kn0 <= to_unsigned(2 + 4, 8);
                end case;
                if s_ys <= 512 then s_ish2 <= '1'; else s_ish2 <= '0'; end if;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);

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
                            when 3      => s_gm <= g_4; s_gh <= h_4; s_gr <= unsigned(registers_in(3));
                            when 4      => s_gm <= g_6; s_gh <= h_6; s_gr <= unsigned(registers_in(5));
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
                            when 3      => g_4 <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_4 <= s_gh;
                            when 4      => g_6 <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_6 <= s_gh;
                            when others => g_p <= unsigned(signed(s_gm) + s_gd(12 downto 0)); h_p <= s_gh;
                        end case;
                        z_gp <= "000";
                        if z_gc = 5 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- [C] the serial MAC: a slot counter decodes slot k at zc = P = 64 + 24 (k - 1) (its sources, keep
            -- and subtract from a small table), the slot loads its operands at P + 2
            -- (clearing the accumulator, or keeping it to chain a sum), runs 22 iterations adding (or
            -- subtracting) the shifted operand, and is read at P + 25.  The slot table is generated by
            -- .straightedge_work/rb_cairo/gen/slots6.py (the integer model computes the same sums).
            z_pre <= '0';
            if s_zone = '0' then
                z_run <= '0'; z_k <= (others => '0');
            elsif s_zc = 63 then
                z_run <= '1'; z_c24 <= (others => '0');
            elsif z_run = '1' then
                if z_c24 = 23 then z_c24 <= (others => '0'); else z_c24 <= z_c24 + 1; end if;
                if z_c24 = 0 then
                    z_pre <= '1'; z_k <= z_k + 1;
                    if z_k = 89 then z_run <= '0'; end if;
                    case to_integer(z_k) is
                        when 0 => z_fai <= to_unsigned(0, 5); z_fbi <= to_unsigned(0, 5); z_kp <= '0'; z_sbs <= '0';
                        when 1 => z_fai <= to_unsigned(0, 5); z_fbi <= to_unsigned(1, 5); z_kp <= '1'; z_sbs <= '0';
                        when 2 => z_fai <= to_unsigned(0, 5); z_fbi <= to_unsigned(0, 5); z_kp <= '0'; z_sbs <= '0';
                        when 3 => z_fai <= to_unsigned(0, 5); z_fbi <= to_unsigned(1, 5); z_kp <= '1'; z_sbs <= '0';
                        when 4 => z_fai <= to_unsigned(1, 5); z_fbi <= to_unsigned(2, 5); z_kp <= '0'; z_sbs <= '0';
                        when 5 => z_fai <= to_unsigned(2, 5); z_fbi <= to_unsigned(3, 5); z_kp <= '0'; z_sbs <= '0';
                        when 6 => z_fai <= to_unsigned(2, 5); z_fbi <= to_unsigned(4, 5); z_kp <= '0'; z_sbs <= '1';
                        when 7 => z_fai <= to_unsigned(3, 5); z_fbi <= to_unsigned(4, 5); z_kp <= '0'; z_sbs <= '0';
                        when 8 => z_fai <= to_unsigned(3, 5); z_fbi <= to_unsigned(3, 5); z_kp <= '0'; z_sbs <= '0';
                        when 9 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(3, 5); z_kp <= '0'; z_sbs <= '0';
                        when 10 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(4, 5); z_kp <= '0'; z_sbs <= '0';
                        when 11 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(5, 5); z_kp <= '0'; z_sbs <= '0';
                        when 12 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(6, 5); z_kp <= '0'; z_sbs <= '0';
                        when 13 => z_fai <= to_unsigned(5, 5); z_fbi <= to_unsigned(6, 5); z_kp <= '0'; z_sbs <= '0';
                        when 14 => z_fai <= to_unsigned(6, 5); z_fbi <= to_unsigned(6, 5); z_kp <= '0'; z_sbs <= '0';
                        when 15 => z_fai <= to_unsigned(7, 5); z_fbi <= to_unsigned(6, 5); z_kp <= '0'; z_sbs <= '0';
                        when 16 => z_fai <= to_unsigned(8, 5); z_fbi <= to_unsigned(6, 5); z_kp <= '0'; z_sbs <= '0';
                        when 17 => z_fai <= to_unsigned(5, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '0'; z_sbs <= '0';
                        when 18 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(8, 5); z_kp <= '1'; z_sbs <= '1';
                        when 19 => z_fai <= to_unsigned(5, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '0'; z_sbs <= '0';
                        when 20 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(9, 5); z_kp <= '1'; z_sbs <= '1';
                        when 21 => z_fai <= to_unsigned(6, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '0'; z_sbs <= '0';
                        when 22 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(8, 5); z_kp <= '1'; z_sbs <= '0';
                        when 23 => z_fai <= to_unsigned(6, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '0'; z_sbs <= '0';
                        when 24 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(9, 5); z_kp <= '1'; z_sbs <= '0';
                        when 25 => z_fai <= to_unsigned(9, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '0'; z_sbs <= '0';
                        when 26 => z_fai <= to_unsigned(10, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '1'; z_sbs <= '1';
                        when 27 => z_fai <= to_unsigned(11, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '0'; z_sbs <= '0';
                        when 28 => z_fai <= to_unsigned(10, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '1'; z_sbs <= '0';
                        when 29 => z_fai <= to_unsigned(12, 5); z_fbi <= to_unsigned(10, 5); z_kp <= '0'; z_sbs <= '0';
                        when 30 => z_fai <= to_unsigned(13, 5); z_fbi <= to_unsigned(10, 5); z_kp <= '1'; z_sbs <= '0';
                        when 31 => z_fai <= to_unsigned(12, 5); z_fbi <= to_unsigned(10, 5); z_kp <= '0'; z_sbs <= '0';
                        when 32 => z_fai <= to_unsigned(13, 5); z_fbi <= to_unsigned(10, 5); z_kp <= '1'; z_sbs <= '1';
                        when 33 => z_fai <= to_unsigned(14, 5); z_fbi <= to_unsigned(11, 5); z_kp <= '0'; z_sbs <= z_A(12) xor z_A(11);
                        when 34 => z_fai <= to_unsigned(15, 5); z_fbi <= to_unsigned(11, 5); z_kp <= '1'; z_sbs <= z_A(12) xor z_A(11);
                        when 35 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(12, 5); z_kp <= '1'; z_sbs <= not (z_A(12) xor z_A(11));
                        when 36 => z_fai <= to_unsigned(16, 5); z_fbi <= to_unsigned(11, 5); z_kp <= '1'; z_sbs <= z_A(12) xor z_A(11);
                        when 37 => z_fai <= to_unsigned(17, 5); z_fbi <= to_unsigned(13, 5); z_kp <= '1'; z_sbs <= '0';
                        when 38 => z_fai <= to_unsigned(18, 5); z_fbi <= to_unsigned(14, 5); z_kp <= '1'; z_sbs <= '0';
                        when 39 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(15, 5); z_kp <= '1'; z_sbs <= '0';
                        when 40 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(16, 5); z_kp <= '1'; z_sbs <= '1';
                        when 41 => z_fai <= to_unsigned(14, 5); z_fbi <= to_unsigned(11, 5); z_kp <= '0'; z_sbs <= z_A(12);
                        when 42 => z_fai <= to_unsigned(15, 5); z_fbi <= to_unsigned(11, 5); z_kp <= '1'; z_sbs <= z_A(12);
                        when 43 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(12, 5); z_kp <= '1'; z_sbs <= not z_A(12);
                        when 44 => z_fai <= to_unsigned(16, 5); z_fbi <= to_unsigned(11, 5); z_kp <= '1'; z_sbs <= z_A(12);
                        when 45 => z_fai <= to_unsigned(17, 5); z_fbi <= to_unsigned(14, 5); z_kp <= '1'; z_sbs <= '1';
                        when 46 => z_fai <= to_unsigned(18, 5); z_fbi <= to_unsigned(13, 5); z_kp <= '1'; z_sbs <= '0';
                        when 47 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(15, 5); z_kp <= '1'; z_sbs <= '0';
                        when 48 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(16, 5); z_kp <= '1'; z_sbs <= '1';
                        when 49 => z_fai <= to_unsigned(19, 5); z_fbi <= to_unsigned(6, 5); z_kp <= '0'; z_sbs <= '0';
                        when 50 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(17, 5); z_kp <= '1'; z_sbs <= '1';
                        when 51 => z_fai <= to_unsigned(19, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '0'; z_sbs <= '0';
                        when 52 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(8, 5); z_kp <= '1'; z_sbs <= '1';
                        when 53 => z_fai <= to_unsigned(5, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '1'; z_sbs <= '0';
                        when 54 => z_fai <= to_unsigned(19, 5); z_fbi <= to_unsigned(3, 5); z_kp <= '0'; z_sbs <= '1';
                        when 55 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(13, 5); z_kp <= '1'; z_sbs <= '0';
                        when 56 => z_fai <= to_unsigned(20, 5); z_fbi <= to_unsigned(4, 5); z_kp <= '1'; z_sbs <= '0';
                        when 57 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(14, 5); z_kp <= '1'; z_sbs <= '1';
                        when 58 => z_fai <= to_unsigned(21, 5); z_fbi <= to_unsigned(16, 5); z_kp <= '1'; z_sbs <= '0';
                        when 59 => z_fai <= to_unsigned(19, 5); z_fbi <= to_unsigned(4, 5); z_kp <= '0'; z_sbs <= '1';
                        when 60 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(14, 5); z_kp <= '1'; z_sbs <= '0';
                        when 61 => z_fai <= to_unsigned(20, 5); z_fbi <= to_unsigned(3, 5); z_kp <= '1'; z_sbs <= '1';
                        when 62 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(13, 5); z_kp <= '1'; z_sbs <= '0';
                        when 63 => z_fai <= to_unsigned(22, 5); z_fbi <= to_unsigned(16, 5); z_kp <= '1'; z_sbs <= '0';
                        when 64 => z_fai <= to_unsigned(20, 5); z_fbi <= to_unsigned(6, 5); z_kp <= '0'; z_sbs <= '0';
                        when 65 => z_fai <= to_unsigned(4, 5); z_fbi <= to_unsigned(17, 5); z_kp <= '1'; z_sbs <= '1';
                        when 66 => z_fai <= to_unsigned(20, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '0'; z_sbs <= '0';
                        when 67 => z_fai <= to_unsigned(6, 5); z_fbi <= to_unsigned(7, 5); z_kp <= '1'; z_sbs <= '0';
                        when 68 => z_fai <= to_unsigned(23, 5); z_fbi <= to_unsigned(18, 5); z_kp <= '0'; z_sbs <= '0';
                        when 69 => z_fai <= to_unsigned(24, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '0'; z_sbs <= '0';
                        when 70 => z_fai <= to_unsigned(25, 5); z_fbi <= to_unsigned(20, 5); z_kp <= '0'; z_sbs <= '0';
                        when 71 => z_fai <= to_unsigned(25, 5); z_fbi <= to_unsigned(20, 5); z_kp <= '0'; z_sbs <= '0';
                        when 72 => z_fai <= to_unsigned(25, 5); z_fbi <= to_unsigned(20, 5); z_kp <= '0'; z_sbs <= '0';
                        when 73 => z_fai <= to_unsigned(25, 5); z_fbi <= to_unsigned(20, 5); z_kp <= '0'; z_sbs <= '0';
                        when 74 => z_fai <= to_unsigned(26, 5); z_fbi <= to_unsigned(21, 5); z_kp <= '0'; z_sbs <= '0';
                        when 75 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 76 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 77 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 78 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 79 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 80 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 81 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 82 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 83 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 84 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 85 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 86 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 87 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when 88 => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                        when others => z_fai <= to_unsigned(27, 5); z_fbi <= to_unsigned(19, 5); z_kp <= '1'; z_sbs <= '0';
                    end case;
                end if;
            end if;
            z_ld <= z_pre;
            if z_ld = '1' then
                v_fa := (others => '0'); v_sx := '0';
                case to_integer(z_fai) is
                    when 0 => v_fa := resize(r_exf, 24); v_sx := '0';
                    when 1 => v_fa := resize(z_gpx, 24); v_sx := '0';
                    when 2 => v_fa := resize(s_xs, 24); v_sx := '0';
                    when 3 => v_fa := resize(s_ys, 24); v_sx := '0';
                    when 4 => v_fa := resize(c_P9, 24); v_sx := '0';
                    when 5 => v_fa := unsigned(resize(c_dU, 24)); v_sx := '1';
                    when 6 => v_fa := unsigned(resize(c_dV, 24)); v_sx := '1';
                    when 7 => v_fa := unsigned(resize(c_lU, 24)); v_sx := '1';
                    when 8 => v_fa := unsigned(resize(c_lV, 24)); v_sx := '1';
                    when 9 => v_fa := unsigned(resize(c_wdU, 24)); v_sx := '1';
                    when 10 => v_fa := resize(c_wP, 24); v_sx := '0';
                    when 11 => v_fa := unsigned(resize(c_wdV, 24)); v_sx := '1';
                    when 12 => v_fa := resize(c_hc, 24); v_sx := '0';
                    when 13 => v_fa := resize(c_hs, 24); v_sx := '0';
                    when 14 => v_fa := resize(z_gq & "0000", 24); v_sx := '0';
                    when 15 => v_fa := resize(z_gq & "000", 24); v_sx := '0';
                    when 16 => v_fa := resize(z_D(19 downto 4), 24); v_sx := '0';
                    when 17 => v_fa := unsigned(resize(f_x0(s_xs), 24)); v_sx := '1';
                    when 18 => v_fa := unsigned(resize(z_y0, 24)); v_sx := '1';
                    when 19 => v_fa := unsigned(z_u0); v_sx := '1';
                    when 20 => v_fa := unsigned(z_r(23 downto 0)); v_sx := '1';
                    when 21 => v_fa := unsigned(resize(f_xa0(s_xs) & "000", 24)); v_sx := '1';
                    when 22 => v_fa := resize(s_ys(11 downto 6) & "000", 24); v_sx := '0';
                    when 23 => v_fa := resize(g_6, 24); v_sx := '0';
                    when 24 => v_fa := resize(m_lat(13 downto 4), 24); v_sx := '0';
                    when 25 => v_fa := resize(z_oma, 24); v_sx := '0';
                    when 26 => v_fa := unsigned(resize(z_x0c, 24)); v_sx := '1';
                    when others => v_fa := resize(z_a12, 24); v_sx := '0';
                end case;
                case to_integer(z_fbi) is
                    when 0 => f_b <= resize(z_fr8, 22);
                    when 1 => f_b <= resize(z_A(2 downto 0), 22);
                    when 2 => f_b <= f_ksh(z_ghi);
                    when 3 => f_b <= resize(c_Cp, 22);
                    when 4 => f_b <= resize(c_Sp, 22);
                    when 5 => f_b <= resize(c_sb, 22);
                    when 6 => f_b <= resize(c_w, 22);
                    when 7 => f_b <= to_unsigned(1, 22);
                    when 8 => f_b <= to_unsigned(8, 22);
                    when 9 => f_b <= to_unsigned(4, 22);
                    when 10 => f_b <= to_unsigned(2, 22);
                    when 11 => f_b <= resize(c_P9, 22);
                    when 12 => f_b <= to_unsigned(98304, 22);
                    when 13 => f_b <= resize(c_Cp & "00", 22);
                    when 14 => f_b <= resize(c_Sp & "00", 22);
                    when 15 => f_b <= to_unsigned(32768, 22);
                    when 16 => f_b <= to_unsigned(2097152, 22);
                    when 17 => f_b <= resize(c_w & "00", 22);
                    when 18 => f_b <= resize(z_m1, 22);
                    when 19 => f_b <= to_unsigned(154, 22);
                    when 20 => f_b <= resize(z_Bq, 22);
                    when others => f_b <= resize(z_a12, 22);
                end case;
                if z_kp = '0' then f_acc <= (others => '0'); end if;
                f_sub <= z_sbs;
                if v_sx = '1' then f_a <= unsigned(resize(signed(v_fa), 42)); else f_a <= resize(v_fa, 42); end if;
            else
                if f_b(0) = '1' then f_acc <= f_addsub(f_acc, f_a, f_sub); end if;
                f_a <= f_a(40 downto 0) & '0';
                f_b <= '0' & f_b(21 downto 1);
            end if;

            -- bring pixel 0 / line 0 into its cell: from 32 cells below (offset by half a cell, so the test is a
            -- sign), 64 conditional steps of one cell for u then for v; the window flag is registered
            if (s_zc >= 1049 and s_zc <= 1112) or (s_zc >= 1241 and s_zc <= 1304) then z_lp <= '1'; else z_lp <= '0'; end if;
            v_r := z_r + signed(resize(c_P9 & "000", 28));
            if z_lp = '1' and z_r(27) = '1' then z_r <= v_r; z_pi <= not z_pi; end if;

            -- the camera tone table: 16 entries a (7.5 + 2.4 (L - mean)) clamped to 0 .. 15 a, one per MAC slot
            tb_we <= '0';
            v_t := shift_right(signed(f_acc(25 downto 0)), 14);
            if v_t(25) = '1' then tb_wd <= (others => '0');
            elsif v_t > signed(resize(z_ymax, 26)) then tb_wd <= z_ymax;
            else tb_wd <= unsigned(v_t(7 downto 0)); end if;
            tb_wa <= t_i(3 downto 0);
            if tb_we = '1' then t_i <= t_i + 1; end if;

            if s_zone = '1' then
                case to_integer(s_zc) is
                    -- the table's writes (the data and address registers above follow the accumulator)
                    when 1865 | 1889 | 1913 | 1937 | 1961 | 1985 | 2009 | 2033 | 2057 | 2081 | 2105 | 2129 | 2153 | 2177 | 2201 | 2225 => tb_we <= '1';
                    -- [B] Drift: hold, then the speed glide (1/8 of the gap per field), Q6
                    when 33 =>
                        v_d := signed(resize(unsigned(registers_in(4)), 11)) - signed(resize(h_5, 11));
                        if unsigned(registers_in(4)) = 0 or unsigned(registers_in(4)) = 1023 or v_d > 1 or v_d < -1 then
                            h_5 <= unsigned(registers_in(4));
                        end if;
                    when 34 =>
                        s_vtg <= shift_left(resize(signed('0' & h_5) - 512, 17), 6);
                        z_m1 <= f_m1(m_lat);
                    when 35 => s_vdd <= s_vtg - s_vgs;
                    when 36 =>
                        if s_glide = '1' then s_vgs <= s_vgs + shift_right(s_vdd, 3);
                        else s_vgs <= s_vtg; end if;
                    -- [B] Drift speed: |v| < 24 still; else 2^-11 .. 2^-3 period per field
                    when 37 =>
                        v_v := resize(shift_right(s_vgs, 6), 11);
                        z_vn <= v_v(10);
                        v_n11 := -v_v;
                        if v_v(10) = '1' then z_av <= unsigned(v_n11(9 downto 0)); else z_av <= unsigned(v_v(9 downto 0)); end if;
                        -- Scale: octaves above 64 virtual px, Q8
                        v_g := shift_left(resize(g_3, 17), 3) - resize(g_3, 17);
                        z_oct <= v_g(15 downto 6);
                    when 38 =>
                        if z_av < 24 then z_vz <= '1'; z_av <= (others => '0');
                        else z_vz <= '0'; z_av <= z_av - 24; end if;
                    when 39 => z_ls <= z_av + shift_right(z_av, 5);
                    when 40 => r_ex_a <= "00" & z_ls(5 downto 0) & "00";
                    when 41 =>
                        r_ex_a <= "00" & z_oct(7 downto 0);
                        z_A <= g_4 xor to_unsigned(4096, 13);                -- 0 = upright
                    when 42 => z_fr8 <= to_unsigned(8, 4) - resize(z_A(2 downto 0), 4);
                    when 43 =>
                        if z_vz = '1' then z_spd <= (others => '0');
                        else z_spd <= resize(r_exf(15 downto 9), 14); end if;
                        z_ssh <= z_ls(8 downto 6);
                    when 44 =>
                        case to_integer(z_oct(9 downto 8)) is
                            when 0      => c_P9 <= resize(r_exf, 19);
                            when 1      => c_P9 <= resize(r_exf & '0', 19);
                            when 2      => c_P9 <= resize(r_exf & "00", 19);
                            when others => c_P9 <= resize(r_exf & "000", 19);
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
                    when 45 => z_D <= f_addsub(z_D, resize(z_spd & "000", 20), z_vn);
                    when 46 =>
                        -- the breathing: a triangle of the drift phase, +-1/16 of the shape about the Form setting
                        if z_D(19) = '1' then z_br <= signed(resize(not z_D(18 downto 10), 11)) - 256;
                        else z_br <= signed(resize(z_D(18 downto 10), 11)) - 256; end if;
                        -- Form: the slope and offset of the half the slider is in (the detent between)
                        if g_p > 4224 then z_ghi <= '1'; z_gpx <= g_p - 4224; else z_ghi <= '0'; z_gpx <= g_p; end if;
                        if g_p < 3968 then z_glo <= '1'; else z_glo <= '0'; end if;
                    when 54 =>
                        -- the Fine outline: P / 16, at least 3 virtual px (SD: 9, two field lines)
                        if s_xs = 4 then
                            if c_P9(18 downto 9) > 144 then c_lw <= c_P9(18 downto 9); else c_lw <= to_unsigned(144, 10); end if;
                        elsif c_P9(18 downto 9) > 48 then c_lw <= c_P9(18 downto 9); else c_lw <= to_unsigned(48, 10); end if;
                    -- the sin table for the MAC's interpolation: T[i], T[i + 1] of sin, then of cos
                    when 63 => r_ex_a <= to_unsigned(256, 10) + resize(z_A(10 downto 3), 10);
                    when 87 => r_ex_a <= to_unsigned(257, 10) + resize(z_A(10 downto 3), 10);
                    when 111 => r_ex_a <= to_unsigned(512, 10) - resize(z_A(10 downto 3), 10);
                    when 135 => r_ex_a <= to_unsigned(511, 10) - resize(z_A(10 downto 3), 10);
                    -- the shape with the breathing, then w and the seam's slant threshold (hw g, from the ROM)
                    when 186 => z_sb1 <= signed(resize(z_s, 15)) + resize(z_br, 15);
                    when 187 =>
                        if z_sb1 < 0 then c_sb <= (others => '0');
                        elsif z_sb1 > 4096 then c_sb <= to_unsigned(4096, 13);
                        else c_sb <= unsigned(z_sb1(12 downto 0)); end if;
                    when 188 => c_w <= to_unsigned(4096, 13) - c_sb;
                    when 189 =>
                        if c_w(12) = '1' then r_ex_a <= to_unsigned(1023, 10);
                        else r_ex_a <= to_unsigned(768, 10) + resize(c_w(11 downto 4), 10); end if;
                    when 192 =>                       -- the seam's half width: 2.5 / 3.125 / 5 vpx (1080 / 720p / SD)
                        case to_integer(s_xs) is
                            when 4      => c_hwg <= r_exf(5 downto 0) & '0';
                            when 3      => c_hwg <= r_exf(6 downto 0) + resize(r_exf(6 downto 2), 7);
                            when others => c_hwg <= r_exf(6 downto 0);
                        end case;
                    when 193 =>
                        case to_integer(s_xs) is
                            when 4      => c_bo <= to_signed(80, 8) - signed(resize(c_hwg, 8));
                            when 3      => c_bo <= to_signed(50, 8) - signed(resize(c_hwg, 8));
                            when others => c_bo <= to_signed(40, 8) - signed(resize(c_hwg, 8));
                        end case;
                    when 354 => c_c4 <= resize(c_P9(18 downto 5), 14) - c_h4;
                    -- the pan knob of each axis, turned by the quadrant: U takes (Cu, -Cv, -Cu, Cv), V (Cv, Cu, -Cv, -Cu)
                    when 855 => if z_A(11) = '1' then z_gq <= g_2; else z_gq <= g_1; end if;
                    when 1047 => if z_A(11) = '1' then z_gq <= g_1; else z_gq <= g_2; end if;
                    when 1114 => z_u0 <= z_r(23 downto 0);           -- z_pi runs on through v: the cell's parity
                    -- the camera: the mix a = 0.84 K6 min(1, mean / 4), the base tones (1 - a) B
                    when 1722 => z_a12 <= z_pr - shift_right(z_pr, 3);
                    when 1723 => z_a12 <= z_a12 - shift_right(z_pr, 5);
                    when 1724 => z_oma <= to_unsigned(4096, 13) - z_a12;
                    when 1725 => z_ymax <= resize(shift_right(resize(z_a12 & "0000", 17) - resize(z_a12, 17), 8), 8);
                    when 1746 => z_x0c <= resize(to_signed(480, 13) - signed(resize(z_gmm, 13)), 12);
                    when 1743 => z_Bq <= f_btone(to_unsigned(0, 2) - z_A(12 downto 11), s_two);
                    when 1767 => z_Bq <= f_btone(to_unsigned(1, 2) - z_A(12 downto 11), s_two);
                    when 1791 => z_Bq <= f_btone(to_unsigned(2, 2) - z_A(12 downto 11), s_two);
                    when 1815 => z_Bq <= f_btone(to_unsigned(3, 2) - z_A(12 downto 11), s_two);
                    when 1840 => t_i <= (others => '0');
                    -- the MAC's stores
                    when 113 => c_Sp <= f_acc(18 downto 3);
                    when 161 => c_Cp <= f_acc(18 downto 3);
                    when 185 =>
                        if z_glo = '1' then
                            if f_acc(24 downto 12) > C_SCQ then z_s <= to_unsigned(C_SCQ, 13); else z_s <= f_acc(24 downto 12); end if;
                        elsif z_ghi = '1' then z_s <= to_unsigned(C_SCQ, 13) + f_acc(24 downto 12);
                        else z_s <= to_unsigned(C_SCQ, 13); end if;
                    when 209 => c_dU <= signed(resize(f_acc(19 downto 4), 16));
                    when 233 => c_dV <= signed(f_acc(19 downto 4));
                    when 257 => c_lU <= signed(resize(f_acc(26 downto 11), 17));
                    when 281 => c_lV <= signed(resize(f_acc(26 downto 11), 17));
                    when 305 => c_hc <= f_acc(33 downto 22);
                    when 329 => c_hs <= f_acc(33 downto 22);
                    when 353 => c_h4 <= f_acc(31 downto 18);
                    when 377 => c_wP <= f_acc(30 downto 9);
                    when 401 => c_wdU <= signed(f_acc(27 downto 12));
                    when 425 => c_wdV <= signed(f_acc(27 downto 12));
                    when 449 => c_wlU <= signed(f_acc(28 downto 12));
                    when 473 => c_wlV <= signed(f_acc(28 downto 12));
                    when 521 => c_KUw <= signed(f_acc(23 downto 0));
                    when 569 => c_OFFu <= signed(f_acc(23 downto 8));
                    when 617 => c_KVw <= signed(f_acc(23 downto 0));
                    when 665 => c_OFFv <= signed(f_acc(23 downto 8));
                    when 713 => c_KWUw <= signed(f_acc(21 downto 0));
                    when 761 => c_KWVw <= signed(f_acc(21 downto 0));
                    when 809 => c_CX11 <= signed(f_acc(15 downto 0));
                    when 857 => c_CY11 <= signed(f_acc(15 downto 0));
                    when 1049 => z_r <= signed(f_acc(40 downto 13)); z_pi <= '0';
                    when 1241 => z_r <= signed(f_acc(40 downto 13));
                    when 1721 => z_pr <= f_acc(21 downto 9);
                    when 1745 => z_gmm <= f_acc(17 downto 6);
                    when 1769 => c_bc(0) <= f_acc(15 downto 8);
                    when 1793 => c_bc(1) <= f_acc(15 downto 8);
                    when 1817 => c_bc(2) <= f_acc(15 downto 8);
                    when 1841 => c_bc(3) <= f_acc(15 downto 8);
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
    -- [L] LINE ENGINE: the row's first-pixel state is taken at the line start;
    -- the NEXT line's is stepped right after (step; test; wrap along u; wrap
    -- along v).  Line 0's comes from the sequencer in the zone.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_R  : signed(24 downto 0);
    begin
        if rising_edge(clk) then
            if s_zone = '1' then
                e_st <= (others => '1');
                case to_integer(s_zc) is
                    when 1289 => n_wu <= signed(f_acc(33 downto 12));
                    when 1361 => n_Fu <= signed(f_acc(23 downto 0));
                    when 1481 => n_cx <= signed(f_acc(39 downto 24));
                    when 1601 => n_cy <= signed(f_acc(39 downto 24));
                    when 1649 => n_wv <= signed(f_acc(33 downto 12));
                    when 1697 => n_Fv <= signed(f_acc(23 downto 0));
                    when 1698 =>
                        n_par <= z_pi xor z_A(11);                       -- odd quadrants swap the squares' axes
                        n_yq <= to_unsigned(1024, 13) + resize(s_ys(11 downto 1), 13);
                        n_row <= (others => '1');
                        n_first <= '1';
                    when others => null;
                end case;
            elsif g_start = '1' then
                l_row <= n_row; l_first <= n_first;
                e_st <= (others => '0');
            elsif e_st /= 31 then
                if e_st = 27 then e_st <= (others => '1'); else e_st <= e_st + 1; end if;
                -- operation e_st / 2: 0 .. 3 step u, v, w u, w v by a line; 4, 5 test the wraps (u past P / 2:
                -- Fu >= dU; v: Fv >= dV + P); 6 .. 9 wrap along u (u and w u back one cell, the centre on by
                -- (2 hc, 2 hs)); 10 .. 13 along v (the centre on by (-2 hs, 2 hc)).  First clock: the operands.
                if e_st(0) = '0' then
                    case to_integer(e_st(4 downto 1)) is
                        when 0 | 4 | 6 => e_A <= resize(n_Fu, 25);
                        when 1 | 5 | 10 => e_A <= resize(n_Fv, 25);
                        when 2 | 7  => e_A <= resize(n_wu, 25);
                        when 3 | 11 => e_A <= resize(n_wv, 25);
                        when 8 | 12 => e_A <= resize(n_cx, 25);
                        when others => e_A <= resize(n_cy, 25);
                    end case;
                    case to_integer(e_st(4 downto 1)) is
                        when 0      => e_B <= resize(c_lU, 25);
                        when 1      => e_B <= resize(c_lV, 25);
                        when 2      => e_B <= resize(c_wlU, 25);
                        when 3      => e_B <= resize(c_wlV, 25);
                        when 4      => e_B <= resize(c_dU, 25);
                        when 5      => e_B <= resize(c_KVw, 25);
                        when 6 | 10 => e_B <= signed(resize(c_P9 & "000", 25));
                        when 7 | 11 => e_B <= signed(resize(c_wP, 25));
                        when 8 | 13 => e_B <= signed(resize(c_hc & '0', 25));
                        when others => e_B <= signed(resize(c_hs & '0', 25));
                    end case;
                    case to_integer(e_st(4 downto 1)) is
                        when 4 | 5 | 6 | 7 | 10 | 11 | 12 => e_sb <= '1';
                        when others => e_sb <= '0';
                    end case;
                    if e_st = 0 then
                        n_first <= '0';
                        v_y := resize(n_yq, 14) + resize(s_ys, 14);
                        n_yq <= v_y(12 downto 0); l_rev <= v_y(13);
                        if v_y(13) = '1' then n_row <= n_row + 1; end if;
                    end if;
                else
                    -- second clock: the sum, written back (wraps only where the test said so)
                    v_R := f_as(e_A, e_B, e_sb);
                    case to_integer(e_st(4 downto 1)) is
                        when 0 => n_Fu <= v_R(23 downto 0);
                        when 1 => n_Fv <= v_R(23 downto 0);
                        when 2 => n_wu <= v_R(21 downto 0);
                        when 3 => n_wv <= v_R(21 downto 0);
                        when 4 => e_wa <= not v_R(24);
                        when 5 => e_wb <= not v_R(24);
                        when 6 => if e_wa = '1' then n_Fu <= v_R(23 downto 0); end if;
                        when 7 => if e_wa = '1' then n_wu <= v_R(21 downto 0); end if;
                        when 8 => if e_wa = '1' then n_cx <= v_R(15 downto 0); end if;
                        when 9 => if e_wa = '1' then n_cy <= v_R(15 downto 0); end if;
                        when 10 => if e_wb = '1' then n_Fv <= v_R(23 downto 0); end if;
                        when 11 => if e_wb = '1' then n_wv <= v_R(21 downto 0); end if;
                        when 12 => if e_wb = '1' then n_cx <= v_R(15 downto 0); end if;
                        when 13 =>
                            if e_wb = '1' then n_cy <= v_R(15 downto 0); end if;
                            n_par <= n_par xor e_wa xor e_wb;
                        when others => null;
                    end case;
                end if;
            end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_wu, v_wv : std_logic;
        variable v_cx, v_cy : signed(15 downto 0);
        variable v_au, v_av, v_awu, v_awv : unsigned(12 downto 0);
        variable v_tr, v_su, v_sv, v_p, v_side : std_logic;
        variable v_bx : signed(7 downto 0);
        variable v_by : signed(7 downto 0);
        variable v_bxu : unsigned(5 downto 0);
        variable v_byu : unsigned(4 downto 0);
        variable v_t9 : unsigned(9 downto 0);
        variable v_F  : std_logic;
        variable v_g0, v_g1, v_g2, v_g3 : unsigned(13 downto 0);
        variable v_s  : unsigned(13 downto 0);
        variable v_t15 : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: the beam accumulators.  Fu, Fv lead by one pixel (Fu = u + dU -+ P / 2): their sign says
            -- whether the NEXT pixel is in the next cell along u / v; every accumulator then takes its wrap.
            v_wu := not b_Fu(23);                             -- u steps up: wrap when the lead reaches 0
            v_wv := b_Fv(23);                                 -- v steps down: wrap when it falls below 0
            if g_start = '1' then
                b_Fu <= n_Fu; b_Fv <= n_Fv; b_wu <= n_wu; b_wv <= n_wv;
                b_cx <= n_cx; b_cy <= n_cy; b_par <= n_par;
            else
                if v_wu = '1' then b_Fu <= b_Fu + c_KUw; b_wu <= b_wu + c_KWUw;
                else b_Fu <= b_Fu + resize(c_dU, 24); b_wu <= b_wu + resize(c_wdU, 22); end if;
                if v_wv = '1' then b_Fv <= b_Fv + c_KVw; b_wv <= b_wv + c_KWVw;
                else b_Fv <= b_Fv + resize(c_dV, 24); b_wv <= b_wv + resize(c_wdV, 22); end if;
                -- the square's centre on the screen: +u is (2 hc, 2 hs), -v is (2 hs, -2 hc)
                if v_wu = '1' and v_wv = '1' then v_cx := c_CX11; v_cy := c_CY11;
                elsif v_wu = '1' then v_cx := signed(resize(c_hc & '0', 16)); v_cy := signed(resize(c_hs & '0', 16));
                elsif v_wv = '1' then v_cx := signed(resize(c_hs & '0', 16)); v_cy := signed(resize(c_hc & '0', 16));
                else v_cx := (others => '0'); v_cy := (others => '0'); end if;
                b_cx <= b_cx + v_cx;
                b_cy <= f_as(b_cy, v_cy, v_wv);
                b_par <= b_par xor v_wu xor v_wv;
            end if;
            -- 2: the local coordinates (Q4); the centre enters the ring (read back 3 clocks later, re-registered)
            s2_u <= resize(b_Fu(23 downto 8) - c_OFFu, 14);
            s2_v <= resize(b_Fv(23 downto 8) - c_OFFv, 14);
            s2_wu <= b_wu(21 downto 8); s2_wv <= b_wv(21 downto 8);
            s2_par <= b_par;
            dl_wp <= dl_wp + 1; dl_rp <= dl_rp + 1;
            -- 3: fold, and swap the axes in odd squares
            v_au := f_oabs(s2_u); v_av := f_oabs(s2_v); v_awu := f_oabs(s2_wu); v_awv := f_oabs(s2_wv);
            if s2_par = '1' then s3_A <= v_av; s3_B <= v_au; s3_WA <= v_awv; s3_WB <= v_awu;
            else s3_A <= v_au; s3_B <= v_av; s3_WA <= v_awu; s3_WB <= v_awv; end if;
            s3_su <= s2_u(13); s3_sv <= s2_v(13);
            s3_par <= s2_par;
            -- 4, 5: D = A - s P / 2 - w B;  E = P - s P / 2 - w A - B;  the segment's distance B - hw
            s4_P1 <= signed(resize(s3_A, 15)) - signed(resize(s3_WB, 15));
            s4_Q1 <= signed(resize(s3_B, 15)) + signed(resize(s3_WA, 15));
            s4_tB <= signed(resize(s3_B, 15)) - resize(c_bo, 15);
            s4_su <= s3_su; s4_sv <= s3_sv; s4_par <= s3_par;
            s5_D <= s4_P1 - signed(resize(c_h4, 15));
            s5_E <= signed(resize(c_c4, 15)) - s4_Q1;
            s5_tB <= s4_tB;
            s5_su <= s4_su; s5_sv <= s4_sv; s5_par <= s4_par;
            -- 6: in a triangle?  the inset forms; the owner (label) and its anchor's side; the centre out of the ring
            v_tr := not s5_D(14); v_su := s5_su; v_sv := s5_sv; v_p := s5_par;
            s6_tri <= v_tr;
            if v_tr = '1' then s6_Dm <= s5_D; else s6_Dm <= not s5_D; end if;
            s6_E <= s5_E;
            s6_tB <= s5_tB;
            if v_p = '0' then
                if v_tr = '1' then
                    if v_su = '1' then s6_lab <= "00"; else s6_lab <= "10"; end if;
                else
                    if v_sv = '1' then s6_lab <= "11"; else s6_lab <= "01"; end if;
                end if;
            else
                if v_tr = '1' then
                    if v_sv = '1' then s6_lab <= "01"; else s6_lab <= "11"; end if;
                else
                    if v_su = '1' then s6_lab <= "10"; else s6_lab <= "00"; end if;
                end if;
            end if;
            v_side := v_tr xor v_p;                           -- the anchor lies along u (else along v)
            s6_xsel <= v_side;
            if v_side = '1' then s6_xsub <= v_su; s6_ysub <= v_su;
            else s6_xsub <= not v_sv; s6_ysub <= v_sv; end if;
            s6_cx <= signed(dl_q(31 downto 16)); s6_cy <= signed(dl_q(15 downto 0));
            -- 7: the owner's distance (a triangle's two edges, or the trapezoid's segment and slant);
            -- the anchor: the own square's edge midpoint on the owner's side
            if s6_tri = '1' then s7_m1 <= s6_Dm; else s7_m1 <= f_min(s6_tB, s6_Dm); end if;
            s7_tE <= s6_E;
            if s6_xsel = '1' then
                s7_ax <= f_as(s6_cx, signed(resize(c_hc, 16)), s6_xsub); s7_ay <= f_as(s6_cy, signed(resize(c_hs, 16)), s6_ysub);
            else
                s7_ax <= f_as(s6_cx, signed(resize(c_hs, 16)), s6_xsub); s7_ay <= f_as(s6_cy, signed(resize(c_hc, 16)), s6_ysub);
            end if;
            s_lab(7) <= s6_lab;
            for i in 8 to 12 loop s_lab(i) <= s_lab(i - 1); end loop;
            -- 8: the inset distance; the anchor's grid block (the bank written last field)
            s8_t <= f_min(s7_m1, s7_tE);
            v_bx := s7_ax(15 downto 8); v_by := s7_ay(15 downto 8);
            if v_bx < signed(resize(c_bxlo, 8)) then v_bxu := c_bxlo;
            elsif v_bx > signed(resize(c_bxhi, 8)) then v_bxu := c_bxhi;
            else v_bxu := unsigned(v_bx(5 downto 0)); end if;
            if v_by(7) = '1' then v_byu := (others => '0');
            elsif v_by > 31 then v_byu := (others => '1');
            else v_byu := unsigned(v_by(4 downto 0)); end if;
            s8_ga <= (not s_bank) & v_byu & v_bxu;
            -- 9 .. 11: coverages of the inset shape and of the Fine outline's inner edge; the held level
            v_t15 := s8_t - signed(resize(c_hwg, 15));
            s9_ts <= f_sat(v_t15);
            s9_t2 <= v_t15 - signed(resize(c_lw, 15));
            s_c1(10) <= f_cv(s9_ts, s_xs);
            for i in 11 to 14 loop s_c1(i) <= s_c1(i - 1); end loop;
            s10_t2s <= f_sat(s9_t2);
            s10_L <= gr_q;
            s_c2(11) <= f_cv(s10_t2s, s_xs);
            for i in 12 to 14 loop s_c2(i) <= s_c2(i - 1); end loop;
            -- 12, 13, 14: the camera step (the table's own register is stage 11) + the base tone -> T (0 .. 15)
            s12_ct <= tb_q;
            s13_T8 <= resize(c_bc(to_integer(s_lab(12))), 9) + resize(s12_ct, 9);
            v_t9 := resize(s13_T8, 10) + 8;
            if v_t9(9 downto 4) > 15 then s14_T <= to_unsigned(15, 4); else s14_T <= v_t9(7 downto 4); end if;
            -- 15: the grey and the coverage.  Ink: white pentagons solid and black ones outlined (Bold), or
            -- only the white pentagons' outlines (Fine)
            v_F := s14_T(3);
            if s_ink = '1' then
                s15_yt <= C_CA_TONE(15);
                if s_fine = '1' then
                    if v_F = '1' then s15_cv <= s_c1(14) - s_c2(14); else s15_cv <= (others => '0'); end if;
                else
                    if v_F = '1' then s15_cv <= s_c1(14); else s15_cv <= s_c1(14) - s_c2(14); end if;
                end if;
            else
                s15_yt <= C_CA_TONE(to_integer(s14_T));
                if s_fine = '1' then s15_cv <= s_c1(14) - s_c2(14); else s15_cv <= s_c1(14); end if;
            end if;
            -- 16, 17: grey x coverage / 16 (gated shifts); the luma is 64 + that, added in the output's first stage
            v_g0 := (others => '0'); v_g1 := (others => '0'); v_g2 := (others => '0'); v_g3 := (others => '0');
            if s15_cv(0) = '1' then v_g0 := resize(s15_yt, 14); end if;
            if s15_cv(1) = '1' then v_g1 := resize(s15_yt & '0', 14); end if;
            if s15_cv(2) = '1' then v_g2 := resize(s15_yt & "00", 14); end if;
            if s15_cv(3) = '1' then v_g3 := resize(s15_yt & "000", 14); end if;
            if s15_cv(4) = '1' then v_g3 := resize(s15_yt & "0000", 14); end if;
            v_s := (v_g0 + v_g1) + (v_g2 + v_g3);
            s16_y <= v_s(13 downto 4);
            s17_y <= s16_y;
            s18_s <= s17_y;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [D] SOURCE FIELD: luma (or the Osc lattice, doubled) -> box of 16 samples,
    -- edge-replicated and reloaded at every line start -> at each 32-virtual-px
    -- block's last pixel a vertical one-pole per block column (reloaded on the
    -- field's first line) -> on each block row's last line its top four bits go
    -- into the grid bank being written (and into the field's sum over the centre
    -- 32 x 32 blocks).  The pixel path reads the other bank.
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

            -- box: sum of the last 16 samples; the samples before the line start count as the first one
            if s_sv = '1' then bx_wp <= bx_wp + 1; bx_rp <= bx_rp + 1;
            else bx_wp <= (others => '0'); bx_rp <= to_unsigned(241, 8); end if;
            if s_bcnt(4) = '0' then v_tap := s_sfirst; else v_tap := bx_q; end if;
            if s_sv = '1' and s_svd = '0' then
                s_sfirst <= s_l8;
                s_bsum <= s_l8 & "0000";
                s_bcnt <= to_unsigned(1, 5);
            elsif s_sv = '1' then
                s_bsum <= s_bsum + s_l8 - v_tap;
                if s_bcnt(4) = '0' then s_bcnt <= s_bcnt + 1; end if;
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
            s_eb <= s_bsum(11 downto 4); s_eq <= st_q(11 downto 0);
            e_v <= k_ev; e_col <= k_evc;
            v_d := signed(resize(s_eb & "0000", 13)) - signed(resize(s_eq, 13));
            if s_ish2 = '1' then v_u := shift_right(v_d, 2); else v_u := shift_right(v_d, 1); end if;
            if l_first = '1' then v_q := s_eb & "0000";
            else v_q := unsigned(signed(s_eq) + v_u(11 downto 0)); end if;
            st_wd <= resize(v_q, 16); st_wa <= e_col; st_we <= e_v;
            gr_wd <= v_q(11 downto 8);
            gr_wa <= s_bank & l_row(4 downto 0) & e_col;
            if e_v = '1' and l_rev = '1' and l_row(6 downto 5) = "00" then gr_we <= '1'; else gr_we <= '0'; end if;
            if e_col >= 14 and e_col <= 45 then gr_mi <= '1'; else gr_mi <= '0'; end if;
            -- the field's sum over the centre 32 x 32 blocks; the zone start keeps it for the next field
            if s_zgo = '1' then
                m_lat <= m_acc; m_acc <= (others => '0');
            elsif gr_we = '1' and gr_mi = '1' then
                m_acc <= m_acc + resize(gr_wd, 14);
            end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [F] OUTPUT CONDITIONING: black outside pixels 0 .. W + 1 (19), luma
    -- [1 2 1] / 4 (22, 23), 13/16 toward black (24), blanking gate (25).
    -- Chroma is 512 on every pixel.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_gav_sr(16) = '1' or s_gav_sr(18) = '1' then s19_y <= to_unsigned(64, 10) + s18_s; else s19_y <= to_unsigned(64, 10); end if;
            s20_y <= s19_y; s21_y <= s20_y;
            s22_ya <= resize(s19_y, 12) + resize(s21_y, 12) + 2;
            s22_yb <= s20_y;
            v_y := s22_ya + shift_left(resize(s22_yb, 12), 1);
            s23_y <= v_y(11 downto 2);
            if s23_y > 64 then v_dl := s23_y - 64; else v_dl := (others => '0'); end if;
            s24_y <= s23_y - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            if s_gav_sr(C_LAT - 2) = '1' then s25_y <= s24_y; else s25_y <= to_unsigned(64, 10); end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s25_y);
    data_out.u       <= std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(to_unsigned(512, 10));
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_q;
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture cairo;
