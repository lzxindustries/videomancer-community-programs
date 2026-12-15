-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Kikuchi v0.1.0 -- Patchbay: a crystal's diffraction bands (Kikuchi lines).
--
-- The patch:
--   sequencer (crystal orientation: Tilt X / Tilt Y / spin + two wobble LFOs) -> 25 rotated ramps, one per
--     plane of atoms, all from ONE rigid rotation (so the bands cross only at the crystal's symmetry poles)
--   each ramp -> a pair of window comparators: the core |n.r| < s|r| and the band |n.r| < 2 s|r|
--     (r = (x - cx, y - cy, L), L = camera length; the windows widen toward the corners like a real detector)
--   comparators -> mixer (core of the three primary planes at double gain; the twelve finest: band only)
--   camera luma -> 8-px box -> vertical slew -> horizontal slews -> x K6 -> soft 4-level quantiser -> + mixer
--   mixer -> edge keyer (dark line ~3 px wide wherever the sum steps) and a colourizer indexed by the sum
--
--   K1  Tilt X     tips the crystal about the horizontal axis (+-0.5 rad): every star slides up / down
--   K2  Tilt Y     tips it about the vertical axis: every star slides sideways
--   K3  Voltage    window width: wide glass panes (0) .. 0.04 (default) .. a hairline web (1023)
--   K4  Speed      bipolar spin about the view axis, +-24 deadband (the wobble never stops)
--   K5  Length     camera length 300 .. 600 (default) .. 1700 virtual px
--   K6  Camera     how many steps the camera adds to the sum (0 .. 4 levels)
--   S7  Draw       Bands / Lines        S8  Lattice  Cubic / Hexagonal
--   S9  Colourizer Hot / Cold           S10 Film     Positive / Negative
--   S11 Source     Video / Osc
--   P12 ORDER      planes open one at a time: 3 at 0 %, 16 at the default, all 25 at 100 %
--
-- Engine:
--   per field: Hardline flute's microcoded engine (37-bit accumulator, 256 x 32 register file, serial 18 x 18
--     multiplier; kikuchi.py assembles the microprogram).  Started at every vblank zone, it writes one bank of
--     the plane table while the line engine reads the other: per plane the centre line's x crossing at row 0
--     and its x step per row, the window factor q = s op / (|n0| xs) and the edge ramp class.
--   per line (computes the NEXT row while the current one is shown, into the idle bank of a two-bank slope
--     buffer): 25 plane slots of 16 clocks, four overlapped stages: table read; xc = xc0 + y dxc (serial);
--     R = |r| at the centre crossing (alpha max + beta min) and hx = R q (serial); 8 deposits.  Each window
--     edge is a linear coverage ramp of 2^k px written as two signed deposits into the SLOPE buffer (+k at the
--     ramp start, -k at its end; read-modify-write, two clocks a deposit); deposits left of the screen go to two
--     line-start registers instead.
--   per pixel: slope += buffer[x] (the word is cleared after it is read); S += slope (Q6.6, modulo 2^12, exact);
--     + the camera; keyer = the range of the sum over 4 px across and 3 rows down (a half-res line store);
--     colourizer RAM (64 steps per palette); key blend; output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16,
--     luma [1 2 1]/4 and 13/16) and the blanking gate.  Generated avid; one latency; virtual 1080-line
--     coordinates.  Colours in the hardware convention (U = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.kikuchi_pkg.all;
use work.all;

architecture kikuchi of program_top is
    constant C_LAT : integer := 20;   -- = processing_delay_clks

    -- [A] timing-ID steps: virtual lines per real line (Q8), half virtual px per real px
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
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    function umax(a, b : unsigned) return unsigned is
    begin
        if a > b then return a; else return b; end if;
    end function;
    function umin(a, b : unsigned) return unsigned is
    begin
        if a > b then return b; else return a; end if;
    end function;

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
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
    signal s_bank : std_logic := '0';                              -- the table bank the engine writes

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
    signal s_field_sr : t_bit_shift := (others => '1');
    signal av : std_logic_vector(0 to C_LAT) := (others => '0');   -- av(k) = the generated avid k clocks back

    -- [B] switches (field latched)
    signal s_lines, s_hex, s_cold, s_neg, s_src : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [C] the per-field engine (Hardline flute's)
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
    signal rf_ram : t_c_kk_rfi := C_KK_RFI;
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_q  : std_logic_vector(31 downto 0) := (others => '0');
    signal e_run : std_logic := '0';
    signal e_ph  : unsigned(1 downto 0) := "11";
    signal e_pc, e_lr : unsigned(8 downto 0) := (others => '0');
    signal e_ir  : std_logic_vector(15 downto 0) := x"F001";
    signal e_irf : std_logic_vector(15 downto 0) := x"F001";
    signal x_mul, x_shr, x_halt, x_out, x_st : std_logic := '0';
    signal x_gate, x_subr, x_shift, x_cz : std_logic := '0';
    signal e_acc, e_b : signed(36 downto 0) := (others => '0');
    signal e_cnt : unsigned(4 downto 0) := (others => '0');
    signal e_out : std_logic;
    signal w_in  : signed(16 downto 0);
    signal r_ex_a : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q : unsigned(15 downto 0) := (others => '0');

    -- [C][E] plane table: two banks of 128 words; the engine writes bank s_bank, the line engine reads the other
    type t_dt is array (0 to 255) of std_logic_vector(31 downto 0);
    signal dt_ram : t_dt := (others => (others => '0'));
    attribute no_rw_check of dt_ram : signal is true;
    signal dt_q, dt_f, dt_wd : std_logic_vector(31 downto 0) := (others => '0');
    signal dt_ra, dt_wa : unsigned(6 downto 0) := (others => '0');
    signal dt_we : std_logic := '0';

    -- [E] the field's constants (loaded from the drawn bank at the zone start)
    signal c_l2   : unsigned(21 downto 0) := to_unsigned(360000, 22);   -- L^2 (virtual px^2)
    signal c_cx   : unsigned(11 downto 0) := to_unsigned(960, 12);      -- the centre column (real px)
    signal c_xm   : unsigned(10 downto 0) := to_unsigned(960, 11);      -- |x - cx| clamp (real px)
    signal c_gc, c_go : unsigned(7 downto 0) := (others => '0');        -- camera / Osc gains
    signal z_ld   : unsigned(2 downto 0) := (others => '0');
    signal z_lrun : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [E] line engine
    signal e_kick : std_logic := '0';
    signal e_row  : unsigned(10 downto 0) := (others => '0');          -- the row being prepared
    signal e_yq   : signed(19 downto 0) := (others => '0');            -- its virtual y - 540, Q8
    signal e_lpar : std_logic := '0';                                   -- its slope-buffer bank
    signal e_pro  : std_logic := '0';                                   -- prologue running
    signal e_pc8  : unsigned(4 downto 0) := (others => '0');
    signal e_loop : std_logic := '0';
    signal e_sc   : unsigned(3 downto 0) := (others => '0');            -- clock in the plane slot
    signal e_si   : unsigned(4 downto 0) := (others => '0');            -- slot = the plane entering stage R
    -- prologue: Y^2 (on stage M1's multiplier) and c = sqrt(Y^2 + L^2) (bit-serial)
    signal q_rad  : unsigned(21 downto 0) := (others => '0');
    signal q_rem  : unsigned(12 downto 0) := (others => '0');
    signal q_res  : unsigned(10 downto 0) := (others => '0');
    signal e_cy   : unsigned(10 downto 0) := to_unsigned(600, 11);
    -- stage R (table words of plane si)
    signal r_w0, r_w1, r_w2, r_w3 : std_logic_vector(31 downto 0) := (others => '0');
    signal r_v : std_logic := '0';
    -- stage M1: xc = xc0 + y dxc (serial, 11 steps), then X, max / min and the partial sums of R
    signal m1_xc0 : signed(31 downto 0) := (others => '0');
    signal m1_q   : unsigned(19 downto 0) := (others => '0');
    signal m1_f   : unsigned(8 downto 0) := (others => '0');
    signal m1_ad  : unsigned(31 downto 0) := (others => '0');
    signal m1_lw  : unsigned(2 downto 0) := (others => '0');
    signal m1_xv  : unsigned(10 downto 0) := (others => '0');
    signal m1_v   : std_logic := '0';
    signal m1_md  : signed(31 downto 0) := (others => '0');
    signal m1_hi  : signed(32 downto 0) := (others => '0');
    signal m1_lo  : unsigned(10 downto 0) := (others => '0');
    signal m1_mr  : unsigned(10 downto 0) := (others => '0');
    signal m1_xs  : signed(33 downto 0) := (others => '0');
    signal m1_xc  : signed(31 downto 0) := (others => '0');
    signal m1_x   : signed(11 downto 0) := (others => '0');

    -- stage M2: R, hx = R q (serial, 12 steps)
    signal m2_xc  : signed(31 downto 0) := (others => '0');
    signal m2_q   : unsigned(19 downto 0) := (others => '0');
    signal m2_f   : unsigned(8 downto 0) := (others => '0');
    signal m2_xv, m2_xf : unsigned(10 downto 0) := (others => '0');
    signal m2_lw  : unsigned(2 downto 0) := (others => '0');
    signal m2_v   : std_logic := '0';
    signal m2_ra, m2_rb : unsigned(10 downto 0) := (others => '0');
    signal m2_r1, m2_r2 : unsigned(11 downto 0) := (others => '0');
    signal m2_md  : unsigned(19 downto 0) := (others => '0');
    signal m2_hi  : unsigned(20 downto 0) := (others => '0');
    signal m2_lo  : unsigned(10 downto 0) := (others => '0');
    signal m2_mr  : unsigned(10 downto 0) := (others => '0');
    -- stage D: edges and deposits
    signal d_xq   : signed(27 downto 0) := (others => '0');             -- xc, Q.4
    signal d_hx   : unsigned(23 downto 0) := (others => '0');           -- hx, Q.4
    signal d_lw   : unsigned(2 downto 0) := (others => '0');
    signal d_gc   : unsigned(1 downto 0) := (others => '0');
    signal d_v    : std_logic := '0';
    signal d_e    : signed(27 downto 0) := (others => '0');
    signal d_a    : signed(23 downto 0) := (others => '0');
    signal d_ok, d_g2 : std_logic := '0';
    signal d_k    : signed(11 downto 0) := (others => '0');
    signal d_pa   : signed(23 downto 0) := (others => '0');
    signal d_pk   : signed(11 downto 0) := (others => '0');
    signal d_pok  : std_logic := '0';
    -- deposit port (to the read-modify-write unit and the left registers)
    signal q_v    : std_logic := '0';
    signal q_a    : signed(23 downto 0) := (others => '0');
    signal q_d    : signed(11 downto 0) := (others => '0');
    signal q_lw   : unsigned(2 downto 0) := (others => '0');
    signal q_g2   : std_logic := '0';
    -- read-modify-write unit (2 clocks a deposit; forwarding from the deposit 2 clocks before)
    signal u1_v, u2_v, u3_v, u4_v, u5_v : std_logic := '0';
    signal u1_a, u2_a, u3_a, u4_a, u5_a : unsigned(10 downto 0) := (others => '0');
    signal u1_d, u2_d, u3_d : signed(11 downto 0) := (others => '0');
    signal u_qf  : std_logic_vector(11 downto 0) := (others => '0');
    signal u_wd  : std_logic_vector(11 downto 0) := (others => '0');
    signal u_wa  : unsigned(10 downto 0) := (others => '0');
    signal u_we  : std_logic := '0';
    -- left registers (deposits left of x = 0): line-start slope and sum, modulo 2^12
    signal l_v1, l_v2 : std_logic := '0';
    signal l_m    : unsigned(11 downto 0) := (others => '0');
    signal l_sh   : unsigned(2 downto 0) := (others => '0');
    signal l_neg1, l_neg2 : std_logic := '0';
    signal l_t    : unsigned(11 downto 0) := (others => '0');
    signal l_sl, l_s0 : unsigned(11 downto 0) := (others => '0');

    -- [D] slope buffers: two banks of 2048 x 12 (line engine bank e_lpar, pixel side the other)
    type t_sb is array (0 to 2047) of std_logic_vector(11 downto 0);
    signal sb0, sb1 : t_sb := (others => (others => '0'));
    attribute no_rw_check of sb0 : signal is true;
    attribute no_rw_check of sb1 : signal is true;
    signal sb0_ra, sb1_ra, sb0_wa, sb1_wa : unsigned(10 downto 0) := (others => '0');
    signal sb0_wd, sb1_wd : std_logic_vector(11 downto 0) := (others => '0');
    signal sb0_we, sb1_we : std_logic := '0';
    signal sb0_q, sb1_q : std_logic_vector(11 downto 0) := (others => '0');
    signal z_swe : std_logic := '0';
    signal z_swa : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [S] source: Osc lattice; camera cell store (one 12-bit vertical-slew state per 8-pixel cell)
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2, s_f3 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_c2, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_gq    : unsigned(7 downto 0) := (others => '0');
    signal s_gm    : unsigned(18 downto 0) := (others => '0');
    signal s_cur, s_old, s_old2, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(15 downto 0) := (others => '0');
    signal s_cq    : unsigned(4 downto 0) := (others => '0');           -- camera levels, Q.2 (quarters)
    signal s_cam   : unsigned(5 downto 0) := (others => '0');           -- camera steps, Q.2 (1.5 a level)

    ---------------------------------------------------------------------------
    -- [P] pixel path (names: the stage whose avid av(k) the value belongs to)
    signal p_x    : unsigned(10 downto 0) := (others => '0');
    signal p_ra   : unsigned(10 downto 0) := (others => '0');
    signal p2_q   : std_logic_vector(11 downto 0) := (others => '0');
    signal p_sl, p_s : unsigned(11 downto 0) := (others => '0');
    signal p_cwa  : unsigned(10 downto 0) := (others => '0');
    signal p_cwe  : std_logic := '0';
    type t_xp is array (1 to 8) of unsigned(10 downto 0);
    signal p_xp   : t_xp := (others => (others => '0'));
    signal p6_t   : unsigned(7 downto 0) := (others => '0');
    signal p7_h0, p7_h1, p7_h2, p7_h3 : unsigned(7 downto 0) := (others => '0');
    -- keyer line store: {sum Q6.2, vertical step} per pixel pair
    type t_ls is array (0 to 1023) of std_logic_vector(11 downto 0);
    signal ls : t_ls := (others => (others => '0'));
    attribute no_rw_check of ls : signal is true;
    signal ls_ra, ls_wa : unsigned(9 downto 0) := (others => '0');
    signal ls_q, ls_f, ls_wd : std_logic_vector(11 downto 0) := (others => '0');
    signal ls_we  : std_logic := '0';
    signal p8_mx0, p8_mn0, p8_mx1, p8_mn1 : unsigned(7 downto 0) := (others => '0');
    signal p8_kv, p8_kvu : unsigned(3 downto 0) := (others => '0');
    signal p_top  : std_logic := '0';
    signal p8_c, p9_c, p10_c : unsigned(7 downto 0) := (others => '0');
    signal p8_t   : unsigned(7 downto 0) := (others => '0');
    signal p9_dh  : unsigned(7 downto 0) := (others => '0');
    signal p9_kv  : unsigned(3 downto 0) := (others => '0');
    signal p10_k  : unsigned(4 downto 0) := (others => '0');
    signal p11_k, p12_k : unsigned(4 downto 0) := (others => '0');
    signal c_ra   : unsigned(7 downto 0) := (others => '0');
    signal c_q, c_f : std_logic_vector(31 downto 0) := (others => '0');
    signal p13_ay, p13_au, p13_av : unsigned(9 downto 0) := (others => '0');
    signal p13_dy, p13_du, p13_dv : signed(10 downto 0) := (others => '0');
    signal p13_k  : unsigned(4 downto 0) := (others => '0');
    signal p14_ay, p14_au, p14_av : unsigned(9 downto 0) := (others => '0');
    signal p14_sy, p14_su, p14_sv : signed(15 downto 0) := (others => '0');
    signal p14_ty, p14_tu, p14_tv : signed(15 downto 0) := (others => '0');
    signal s_y16, s_u16, s_v16 : unsigned(9 downto 0) := to_unsigned(512, 10);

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
    signal s_y17, s_y18, s_u18, s_v18 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y19, s_u19, s_v19 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y20 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u20, s_v20 : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q <= C_KK_TAB(to_integer(r_ex_a));
        end if;
    end process p_rom;

    p_dtram : process(clk)
    begin
        if rising_edge(clk) then
            dt_q <= dt_ram(to_integer((not s_bank) & dt_ra));
            if dt_we = '1' then dt_ram(to_integer(s_bank & dt_wa)) <= dt_wd; end if;
        end if;
    end process p_dtram;

    p_sb0 : process(clk)
    begin
        if rising_edge(clk) then
            sb0_q <= sb0(to_integer(sb0_ra));
            if sb0_we = '1' then sb0(to_integer(sb0_wa)) <= sb0_wd; end if;
        end if;
    end process p_sb0;

    p_sb1 : process(clk)
    begin
        if rising_edge(clk) then
            sb1_q <= sb1(to_integer(sb1_ra));
            if sb1_we = '1' then sb1(to_integer(sb1_wa)) <= sb1_wd; end if;
        end if;
    end process p_sb1;

    p_lbram : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lbram;

    p_lsram : process(clk)
    begin
        if rising_edge(clk) then
            ls_q <= ls(to_integer(ls_ra));
            if ls_we = '1' then ls(to_integer(ls_wa)) <= ls_wd; end if;
        end if;
    end process p_lsram;

    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            c_q <= C_KK_PAL(to_integer(c_ra));
        end if;
    end process p_pal;

    -- chroma box input, 8 samples back
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= cring(to_integer(s_dr));
            cring(to_integer(s_dp)) <= std_logic_vector(s_u16(9 downto 2)) & std_logic_vector(s_v16(9 downto 2));
            s_fa <= s_qa;
        end if;
    end process p_cring;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] SWITCHES + the zone's constant load
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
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
                s_bank  <= not s_bank;
                s_lines <= registers_in(6)(0);
                s_hex   <= registers_in(6)(1);
                s_cold  <= registers_in(6)(2);
                s_neg   <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= resize(shift_right(resize(s_ys, 19) * to_unsigned(121, 7), 8), 10);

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
    -- [C] THE PER-FIELD ENGINE (Hardline flute's).  Started at every zone start
    -- from address 0; three clocks per micro-op (register-file read, operand,
    -- execute), serial multiply (18 steps) and shift.  ACC = 37 bits; MUL =
    -- ACC(17:0) x operand(17:0), both signed.  It writes the plane table bank
    -- s_bank while the line engine draws from the other.
    ---------------------------------------------------------------------------
    -- (ROM words are sign-extended: the plane normals are two's complement)
    with e_irf(3 downto 0) select w_in <=
        signed(resize(s_ys, 17))            when x"8",
        signed(resize(s_xs, 17))            when x"9",
        resize(signed(r_ex_q), 17)          when x"B",
        signed(resize(s_w, 17))             when x"C",
        (others => '0')                     when x"A" | x"D" | x"E" | x"F",
        signed(resize(unsigned(registers_in(to_integer(unsigned(e_irf(2 downto 0))))), 17)) when others;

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
                            when others => v_cond := s_hex;
                        end case;
                        v_cond := v_cond xor v_arg(3);
                        if v_op = OP_SKIP and v_cond = '1' then e_pc <= e_pc + 2;
                        elsif v_op = OP_JMP then e_pc <= unsigned(v_arg(8 downto 0));
                        elsif v_op = OP_CALL then e_pc <= unsigned(v_arg(8 downto 0)); e_lr <= e_pc + 1;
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
                e_ir <= C_KK_UC(to_integer(e_pc));
            end if;

            -- outputs: the table ROM's address, the plane table's write address and data
            dt_we <= '0';
            if dt_we = '1' then dt_wa <= dt_wa + 1; end if;
            if e_out = '1' then
                case e_irf(1 downto 0) is
                    when "00"   => r_ex_a <= unsigned(e_acc(7 downto 0));
                    when "01"   => dt_wa <= unsigned(e_acc(6 downto 0));
                    when others => dt_wd <= std_logic_vector(e_acc(31 downto 0)); dt_we <= '1';
                end case;
            end if;
        end if;
    end process p_eng;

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
    -- [E] LINE ENGINE.  Kicked in the zone (row 0, after the constants load)
    -- and at every line start (the next row).  Prologue: Y^2 on stage M1's
    -- multiplier, c = sqrt(Y^2 + L^2) bit-serially.  Then 28 plane slots of 16
    -- clocks; plane p is read in slot p, multiplied in p + 1 and p + 2,
    -- deposited in p + 3.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_y   : signed(19 downto 0);
        variable v_ay  : unsigned(10 downto 0);
        variable v_t13 : unsigned(12 downto 0);
        variable v_s   : signed(33 downto 0);
        variable v_p   : signed(35 downto 0);
        variable v_x   : signed(26 downto 0);
        variable v_ax  : unsigned(11 downto 0);
        variable v_xv  : unsigned(12 downto 0);
        variable v_u   : unsigned(21 downto 0);
        variable v_xf  : unsigned(19 downto 0);
        variable v_r12 : unsigned(11 downto 0);
        variable v_o   : signed(27 downto 0);
        variable v_e   : signed(27 downto 0);
        variable v_a   : signed(27 downto 0);
        variable v_g   : unsigned(1 downto 0);
        variable v_sg  : std_logic;
        variable v_k   : unsigned(11 downto 0);
        variable v_w   : signed(23 downto 0);
        variable v_ed  : unsigned(1 downto 0);
        variable v_pl  : unsigned(5 downto 0);
        variable v_na  : signed(23 downto 0);
    begin
        if rising_edge(clk) then
            -- constants of the drawn bank, read at the zone start
            z_lrun <= '0';
            if s_zone = '1' and s_zc = 4 then z_ld <= (others => '0'); z_lrun <= '1'; end if;
            if z_lrun = '1' or z_ld /= 0 then
                if z_ld /= 7 then z_ld <= z_ld + 1; end if;
            end if;
            case to_integer(z_ld) is
                when 3 => c_l2 <= unsigned(dt_f(21 downto 0));
                when 4 => c_cx <= unsigned(dt_f(11 downto 0)); c_xm <= unsigned(dt_f(10 downto 0));
                when 5 => c_gc <= unsigned(dt_f(7 downto 0)); c_go <= unsigned(dt_f(7 downto 0));
                when others => null;
            end case;
            dt_f <= dt_q;

            -- kick: the zone (row 0) or a line start (the next row)
            e_kick <= '0';
            if s_zone = '1' and s_zc = 2072 then
                e_kick <= '1'; e_row <= (others => '0'); e_yq <= to_signed(-138240, 20); e_lpar <= '0';
            elsif g_start = '1' then
                e_kick <= '1'; e_row <= e_row + 1; e_yq <= e_yq + signed(resize(s_ys, 20)); e_lpar <= not e_lpar;
            end if;

            -- table read address (constants at the zone start, else stage R)
            if z_lrun = '1' or (z_ld /= 0 and z_ld < 3) then
                dt_ra <= to_unsigned(100, 7) + resize(z_ld, 7);
            else
                dt_ra <= resize(e_si(4 downto 0), 5) & e_sc(1 downto 0);
            end if;

            ---------------- prologue
            if e_kick = '1' then
                e_pro <= '1'; e_pc8 <= (others => '0'); e_loop <= '0';
            elsif e_pro = '1' then
                e_pc8 <= e_pc8 + 1;
            end if;
            if e_pro = '1' then
                case to_integer(e_pc8) is
                    when 0 =>
                        v_y := shift_right(e_yq, 8);
                        if v_y < 0 then v_y := -v_y; end if;
                        v_ay := unsigned(v_y(10 downto 0));
                        m1_md <= signed(resize(v_ay, 32)); m1_mr <= v_ay; m1_hi <= (others => '0');
                    when 12 =>
                        q_rad <= unsigned(m1_hi(10 downto 0)) & m1_lo;
                    when 13 =>
                        q_rad <= q_rad + c_l2;
                        q_rem <= (others => '0'); q_res <= (others => '0');
                    when 26 =>
                        e_cy <= q_res;
                        e_pro <= '0'; e_loop <= '1'; e_sc <= (others => '0'); e_si <= (others => '0');
                    when others =>
                        if e_pc8 >= 14 and e_pc8 <= 24 then
                            -- one result bit: rem = rem * 4 + next two radicand bits; trial = res * 4 + 1
                            v_t13 := q_rem(10 downto 0) & q_rad(21 downto 20);
                            if v_t13 >= (q_res(10 downto 0) & "01") then
                                q_rem <= v_t13 - (q_res(10 downto 0) & "01");
                                q_res <= q_res(9 downto 0) & '1';
                            else
                                q_rem <= v_t13;
                                q_res <= q_res(9 downto 0) & '0';
                            end if;
                            q_rad <= q_rad(19 downto 0) & "00";
                        end if;
                end case;
            end if;

            ---------------- plane loop
            if e_loop = '1' then
                e_sc <= e_sc + 1;
                if e_sc = 15 then
                    if e_si = 27 then e_loop <= '0'; else e_si <= e_si + 1; end if;
                end if;
            end if;

            -- stage R: words of plane si arrive (fabric copy) at sc 3 .. 6
            if e_loop = '1' then
                case to_integer(e_sc) is
                    when 3 => r_w0 <= dt_f;
                    when 4 => r_w1 <= dt_f;
                    when 5 => r_w2 <= dt_f;
                    when 6 => r_w3 <= dt_f;
                    when others => null;
                end case;
            end if;

            -- shared serial multiplier of stage M1 (prologue Y^2 and the plane's y * dxc): arithmetic
            -- right shift of {hi, lo}, add when the multiplier's LSB is 1
            if (e_pro = '1' and e_pc8 >= 1 and e_pc8 <= 11) or (e_loop = '1' and e_sc >= 1 and e_sc <= 11) then
                if m1_mr(0) = '1' then v_s := resize(m1_hi, 34) + resize(m1_md, 34);
                else v_s := resize(m1_hi, 34); end if;
                m1_hi <= v_s(33 downto 1);
                m1_lo <= v_s(0) & m1_lo(10 downto 1);
                m1_mr <= '0' & m1_mr(10 downto 1);
            end if;

            if e_loop = '1' then
                -- slot handover: R -> M1 -> M2 -> D
                if e_sc = 15 then
                    if e_si <= 24 then m1_v <= '1'; else m1_v <= '0'; end if;
                    m1_xc0 <= signed(r_w0); m1_q <= unsigned(r_w2(19 downto 0)); m1_f <= unsigned(r_w3(8 downto 0));
                    m1_md <= signed(r_w1); m1_mr <= e_row; m1_hi <= (others => '0'); m1_lo <= (others => '0');
                    m2_v <= m1_v; m2_xc <= m1_xc; m2_q <= m1_q; m2_f <= m1_f; m2_xv <= m1_xv; m2_lw <= m1_lw;
                    d_v <= m2_v;
                    d_xq <= resize(shift_right(m2_xc, 4), 28);
                    d_hx <= resize(m2_hi & m2_lo(10), 24);                  -- R q >> 10 (Q.4)
                    d_lw <= m2_lw;
                    v_pl := resize(e_si, 6) - 2;
                    if v_pl < 3 or (s_hex = '1' and v_pl = 6) then d_gc <= "10";
                    elsif v_pl >= 13 then d_gc <= "00";
                    else d_gc <= "01"; end if;
                end if;

                -- stage M1 tail: xc (saturated), X = clamp(xc - cx), |X| in virtual px; the ramp class from |dxc|
                case to_integer(e_sc) is
                    when 12 =>
                        v_p := resize(m1_hi, 36) sll 3;
                        v_p := v_p + signed(resize(m1_lo(10 downto 8), 36));
                        m1_xs <= resize(m1_xc0, 34) + v_p(33 downto 0);
                        if m1_md < 0 then m1_ad <= unsigned(-m1_md); else m1_ad <= unsigned(m1_md); end if;
                    when 13 =>
                        if m1_xs > to_signed(1073741823, 34) then m1_xc <= to_signed(1073741823, 32);
                        elsif m1_xs < to_signed(-1073741824, 34) then m1_xc <= to_signed(-1073741824, 32);
                        else m1_xc <= m1_xs(31 downto 0); end if;
                        v_x := resize(shift_right(m1_xs, 8), 27) - signed(resize(c_cx, 27));
                        if v_x > signed(resize(c_xm, 27)) then v_x := signed(resize(c_xm, 27));
                        elsif v_x < -signed(resize(c_xm, 27)) then v_x := -signed(resize(c_xm, 27)); end if;
                        m1_x <= v_x(11 downto 0);
                        -- edge ramp 2^lw px: lw = how many of |dxc| >= 1.33, 2.66, 5.3, 10.6, 21.3, 42.6 px a row hold
                        if m1_ad >= 2789216 then m1_lw <= "110";
                        elsif m1_ad >= 1394608 then m1_lw <= "101";
                        elsif m1_ad >= 697304 then m1_lw <= "100";
                        elsif m1_ad >= 348652 then m1_lw <= "011";
                        elsif m1_ad >= 174326 then m1_lw <= "010";
                        elsif m1_ad >= 87163 then m1_lw <= "001";
                        else m1_lw <= "000"; end if;
                    when 14 =>
                        if m1_x < 0 then v_ax := unsigned(-m1_x); else v_ax := unsigned(m1_x); end if;
                        case to_integer(s_xs) is
                            when 4      => v_xv := shift_left(resize(v_ax, 13), 1);
                            when 3      => v_xv := resize(v_ax, 13) + resize(v_ax(11 downto 1), 13);
                            when others => v_xv := resize(v_ax, 13);
                        end case;
                        if v_xv(12 downto 11) /= "00" then v_xv := to_unsigned(2047, 13); end if;
                        m1_xv <= v_xv(10 downto 0);
                    when others => null;
                end case;

                -- stage M2: X' = f |X| (f: the plane's corner-widening factor), R = alpha max(X', c) + beta min
                -- (alpha = 1 - 1/32 - 1/128, beta = 1/4 + 1/8 + 1/64 + 1/128), hx = R q (11 steps; q Q.14)
                case to_integer(e_sc) is
                    when 0 =>
                        v_xf := m2_xv * m2_f;
                        m2_xf <= v_xf(18 downto 8);
                    when 1 =>
                        m2_ra <= umax(m2_xf, e_cy); m2_rb <= umin(m2_xf, e_cy);
                    when 2 =>
                        m2_r1 <= resize(m2_ra, 12) - resize(m2_ra(10 downto 5), 12) - resize(m2_ra(10 downto 7), 12);
                        m2_r2 <= resize(m2_rb(10 downto 2), 12) + resize(m2_rb(10 downto 3), 12)
                                 + resize(m2_rb(10 downto 6), 12) + resize(m2_rb(10 downto 7), 12);
                    when 3 =>
                        v_r12 := m2_r1 + m2_r2;
                        if v_r12(11) = '1' then m2_mr <= (others => '1'); else m2_mr <= v_r12(10 downto 0); end if;
                        m2_md <= m2_q;
                        m2_hi <= (others => '0'); m2_lo <= (others => '0');
                    when 15 => null;
                    when others =>
                        if m2_mr(0) = '1' then v_u := resize(m2_hi, 22) + resize(m2_md, 22);
                        else v_u := resize(m2_hi, 22); end if;
                        m2_hi <= v_u(21 downto 1);
                        m2_lo <= v_u(0) & m2_lo(10 downto 1);
                        m2_mr <= '0' & m2_mr(10 downto 1);
                end case;

                -- stage D: edge e at sc 4e (E), 4e + 1 (ramp start), deposits at 4e + 2 (start) and 4e + 4 (end)
                v_ed := e_sc(3 downto 2);
                if e_sc(1 downto 0) = "00" then
                    -- edges 0 / 3: the band (2 hx), 1 / 2: the core (hx); 0 / 1 left of the centre line
                    if (v_ed(0) xor v_ed(1)) = '0' then v_o := signed(resize(d_hx & '0', 28)); else v_o := signed(resize(d_hx, 28)); end if;
                    if v_ed(1) = '0' then d_e <= d_xq - v_o; else d_e <= d_xq + v_o; end if;
                elsif e_sc(1 downto 0) = "01" then
                    -- start = floor(E + 1.5 - w / 2), Q.4 -> integer
                    v_a := d_e + 24 - shift_left(to_signed(8, 28), to_integer(d_lw));
                    d_a <= v_a(27 downto 4);
                    -- gain: band edges (0, 3) 1, core edges (1, 2) gc; sign + on the left edges
                    if v_ed = "01" or v_ed = "10" then v_g := d_gc; else v_g := "01"; end if;
                    if v_g = "00" or d_v = '0' then d_ok <= '0'; else d_ok <= '1'; end if;
                    d_g2 <= v_g(1);
                    v_k := shift_left(resize(v_g, 12), 6 - to_integer(d_lw));
                    if v_ed(1) = '0' then d_k <= signed(v_k); else d_k <= -signed(v_k); end if;
                end if;
            end if;

            -- deposit port: the start deposit at sc 4e + 2, its end (start + w, -k) at 4e + 4
            q_v <= '0';
            if e_loop = '1' and e_sc(1 downto 0) = "10" then
                q_v <= d_ok; q_a <= d_a; q_d <= d_k; q_lw <= d_lw; q_g2 <= d_g2;
                d_pa <= d_a + shift_left(to_signed(1, 24), to_integer(d_lw)); d_pk <= -d_k; d_pok <= d_ok;
            elsif (e_loop = '1' and e_sc(1 downto 0) = "00" and e_sc /= 0) or (e_sc = 0 and d_pok = '1') then
                q_v <= d_pok; q_a <= d_pa; q_d <= d_pk; d_pok <= '0';
            end if;
            if e_kick = '1' then d_pok <= '0'; end if;

            -- left of the screen: slope0 += d; S0 += d * (-a) (mod 2^12; d = +-g 2^(6 - lw))
            l_v1 <= '0';
            if q_v = '1' and q_a < 0 then
                l_v1 <= '1';
                v_na := -q_a;
                l_m <= unsigned(v_na(11 downto 0));
                if q_g2 = '1' then l_sh <= 7 - q_lw; else l_sh <= 6 - q_lw; end if;
                l_neg1 <= q_d(11);
                l_sl <= l_sl + unsigned(q_d);
            end if;
            l_v2 <= l_v1; l_neg2 <= l_neg1;
            l_t <= shift_left(l_m, to_integer(l_sh));
            if l_v2 = '1' then
                if l_neg2 = '1' then l_s0 <= l_s0 - l_t; else l_s0 <= l_s0 + l_t; end if;
            end if;
            if e_kick = '1' then l_sl <= (others => '0'); l_s0 <= (others => '0'); end if;

            -- read-modify-write: 1 address, 2 EBR data, 3 fabric, 4 sum (forwarded from the deposit two
            -- clocks earlier when it hits the same word), 5 write
            if q_v = '1' and q_a >= 0 and q_a < signed(resize(s_w, 24)) then u1_v <= '1'; else u1_v <= '0'; end if;
            u1_a <= unsigned(q_a(10 downto 0)); u1_d <= q_d;
            u2_v <= u1_v; u2_a <= u1_a; u2_d <= u1_d;
            u3_v <= u2_v; u3_a <= u2_a; u3_d <= u2_d;
            if e_lpar = '0' then u_qf <= sb0_q; else u_qf <= sb1_q; end if;
            u4_v <= u3_v; u4_a <= u3_a; u5_v <= u4_v; u5_a <= u4_a;
            u_we <= u3_v;
            if u3_v = '1' then
                u_wa <= u3_a;
                if u5_v = '1' and u5_a = u3_a then
                    u_wd <= std_logic_vector(signed(u_wd) + u3_d);
                else
                    u_wd <= std_logic_vector(signed(u_qf) + u3_d);
                end if;
            end if;
        end if;
    end process p_line;

    -- slope buffer ports: the line engine's bank (e_lpar) gets the read-modify-write, the other the pixel
    -- side's read and clear
    p_sweep : process(clk)
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc >= 8 and s_zc < 2056 then z_swe <= '1'; else z_swe <= '0'; end if;
            z_swa <= resize(s_zc - 8, 11);
        end if;
    end process p_sweep;

    sb0_ra <= u1_a when e_lpar = '0' else p_ra;
    sb1_ra <= u1_a when e_lpar = '1' else p_ra;
    sb0_wa <= z_swa when z_swe = '1' else u_wa when e_lpar = '0' else p_cwa;
    sb1_wa <= z_swa when z_swe = '1' else u_wa when e_lpar = '1' else p_cwa;
    sb0_wd <= (others => '0') when z_swe = '1' or e_lpar = '1' else u_wd;
    sb1_wd <= (others => '0') when z_swe = '1' or e_lpar = '0' else u_wd;
    sb0_we <= '1' when z_swe = '1' else u_we when e_lpar = '0' else p_cwe;
    sb1_we <= '1' when z_swe = '1' else u_we when e_lpar = '1' else p_cwe;

    ---------------------------------------------------------------------------
    -- [S] Source: Osc (2-D triangle lattice, drifting) or camera luma
    -- ((Y >> 2) - 64), averaged over 8-pixel cells and scaled by the source gain,
    -- each cell slewed down the screen (one pole, 1/4 per line; the state lives
    -- in the cell store), then slewed across by two one-pole filters (1/8 per
    -- pixel), then a 4-level quantiser with a short ramp between levels (quarter steps)
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(13 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_f : signed(9 downto 0);
        variable v_r : unsigned(2 downto 0);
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
            if s_src = '1' then
                s_lin <= s_osum;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 64 then s_lin <= v_l - 64; else s_lin <= (others => '0'); end if;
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
            if s_src = '1' then s_gq <= c_go; else s_gq <= c_gc; end if;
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
            -- 3: gain (sum8 x gain), 4: state += (scaled - state) / 4
            s_gm <= s_sum8 * s_gq;
            s_old2 <= s_old; s_c2 <= s_fcell; s_f2 <= s_f1;
            v_d := signed(resize(s_gm(18 downto 6), 14)) - signed(resize(s_old2, 14));
            v_d := signed(resize(s_old2, 14)) + shift_right(v_d, 2);
            if v_d < 0 then s_new <= (others => '0');
            elsif v_d > 4095 then s_new <= (others => '1');
            else s_new <= unsigned(v_d(11 downto 0)); end if;
            s_wcell <= s_c2;
            s_f3    <= s_f2;
            -- 5: write
            s_lb_we <= s_f3;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);

            -- pixel side: the cell stream (the line above's state), two slews across, soft quantiser
            s_lv <= unsigned(s_lb_q(11 downto 0));
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 3);
            s_h1 <= unsigned(v_e(15 downto 0));
            v_e  := signed(resize(s_h1, 17)) - signed(resize(s_h2, 17));
            v_e  := signed(resize(s_h2, 17)) + shift_right(v_e, 3);
            s_h2 <= unsigned(v_e(15 downto 0));
            -- levels = h2 / 2^13 (0 .. 7.99); a short ramp (1/16 of a level of h2) between levels, in quarters
            v_f := signed(resize(s_h2(12 downto 7), 10)) - 30;
            if v_f < 0 then v_r := "000";
            elsif v_f > 4 then v_r := "100";
            else v_r := unsigned(v_f(2 downto 0)); end if;
            if s_h2(15) = '1' then s_cq <= to_unsigned(16, 5);                  -- capped at four levels
            else s_cq <= resize(s_h2(14 downto 13) & "00", 5) + resize(v_r, 5); end if;
            -- a camera level weighs 1.5 sum steps
            s_cam <= resize(s_cq, 6) + resize(s_cq(4 downto 1), 6);
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_t   : unsigned(8 downto 0);
        variable v_d   : unsigned(7 downto 0);
        variable v_ci  : unsigned(7 downto 0);
        variable v_ay, v_au, v_av : unsigned(9 downto 0);
        variable v_by, v_bu, v_bv : unsigned(9 downto 0);
        variable v_kk  : unsigned(4 downto 0);
        variable v_r   : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- 0: beam column; 1 read address; 2 slope buffer word; 3 fabric copy; 4 slope; 5 sum (named by the
            -- stage that holds them)
            if g_start = '1' then p_x <= (others => '0'); elsif g_avid = '1' then p_x <= p_x + 1; end if;
            p_ra <= p_x;
            if e_row = 1 then p_top <= '1'; else p_top <= '0'; end if;   -- row 0 on screen (row 1 being prepared)
            p_xp(1) <= p_x;
            for k in 2 to 8 loop p_xp(k) <= p_xp(k - 1); end loop;
            if e_lpar = '0' then p2_q <= sb1_q; else p2_q <= sb0_q; end if;
            -- clear the word after it is read (two clocks behind the read)
            p_cwa <= p_xp(2); p_cwe <= av(2);
            if g_start = '1' then
                p_sl <= l_sl; p_s <= l_s0;
            else
                if av(3) = '1' then p_sl <= p_sl + unsigned(p2_q); end if;
                if av(4) = '1' then p_s <= p_s + p_sl; end if;
            end if;
            -- 6: T = sum (Q6.2) + camera steps, saturating
            v_t := resize(p_s(11 downto 4), 9) + resize(s_cam, 9);
            if v_t(8) = '1' then p6_t <= (others => '1'); else p6_t <= v_t(7 downto 0); end if;
            -- 7: the horizontal window T(x) .. T(x - 3); line store read (issued at 5) arrives
            p7_h0 <= p6_t; p7_h1 <= p7_h0; p7_h2 <= p7_h1; p7_h3 <= p7_h2;
            ls_ra <= p_xp(4)(10 downto 1);
            ls_f <= ls_q;
            -- 8: pair max / min; the vertical step |T - T(above)|; the colour sample T(x - 1)
            p8_mx0 <= umax(p7_h0, p7_h1); p8_mn0 <= umin(p7_h0, p7_h1);
            p8_mx1 <= umax(p7_h2, p7_h3); p8_mn1 <= umin(p7_h2, p7_h3);
            if p7_h0 > unsigned(ls_f(11 downto 4)) then v_d := p7_h0 - unsigned(ls_f(11 downto 4));
            else v_d := unsigned(ls_f(11 downto 4)) - p7_h0; end if;
            -- the top row has no row above (the store holds the previous field's last row): no vertical key
            if p_top = '1' then p8_kv <= (others => '0'); p8_kvu <= (others => '0');
            else
                if v_d > 15 then p8_kv <= (others => '1'); else p8_kv <= v_d(3 downto 0); end if;
                p8_kvu <= unsigned(ls_f(3 downto 0));
            end if;
            p8_t <= p7_h0;
            p8_c <= p7_h1;
            -- line store write: {T, vertical step} of the even pixel
            ls_we <= av(8) and not p_xp(8)(0);
            ls_wa <= p_xp(8)(10 downto 1);
            -- 9: horizontal range, vertical key (this row's step and the row above's)
            p9_dh <= umax(p8_mx0, p8_mx1) - umin(p8_mn0, p8_mn1);
            p9_kv <= umax(p8_kv, p8_kvu);
            ls_wd <= std_logic_vector(p8_t) & std_logic_vector(p8_kv);
            p9_c <= p8_c;
            -- 10: key = clamp((max - 1) * 16 / 3) over quarter steps; colour address
            if p9_dh > resize(p9_kv, 8) then v_d := p9_dh; else v_d := resize(p9_kv, 8); end if;
            case to_integer(v_d) is
                when 0 | 1  => v_kk := to_unsigned(0, 5);
                when 2      => v_kk := to_unsigned(5, 5);
                when 3      => v_kk := to_unsigned(11, 5);
                when others => v_kk := to_unsigned(16, 5);
            end case;
            p10_k <= v_kk;
            if s_lines = '1' then v_t := resize(p9_c, 9) + 8; else v_t := resize(p9_c, 9); end if;
            if v_t > 63 then v_ci := to_unsigned(63, 8); else v_ci := v_t(7 downto 0); end if;
            c_ra <= s_neg & s_cold & v_ci(5 downto 0);
            -- 11: colour RAM data; 12: fabric copy
            p11_k <= p10_k;
            c_f <= c_q; p12_k <= p11_k;
            -- 13: A (the key's off colour) and B - A (B = its on colour)
            v_by := unsigned(c_f(29 downto 20)); v_bu := unsigned(c_f(19 downto 10)); v_bv := unsigned(c_f(9 downto 0));
            if s_lines = '0' then
                v_ay := v_by; v_au := v_bu; v_av := v_bv;
                v_by := to_unsigned(64, 10); v_bu := to_unsigned(512, 10); v_bv := to_unsigned(512, 10);
            elsif s_neg = '0' then
                -- Lines: a navy ground tinted 1/8 by the sum's colour
                v_ay := to_unsigned(52, 10) + resize(v_by(9 downto 3), 10);
                v_au := to_unsigned(416, 10) + resize(v_bu(9 downto 3), 10);
                v_av := to_unsigned(500, 10) + resize(v_bv(9 downto 3), 10);
            else
                v_ay := unsigned(C_KK_PAPER(29 downto 20)); v_au := unsigned(C_KK_PAPER(19 downto 10));
                v_av := unsigned(C_KK_PAPER(9 downto 0));
            end if;
            p13_ay <= v_ay; p13_au <= v_au; p13_av <= v_av;
            p13_dy <= signed(resize(v_by, 11)) - signed(resize(v_ay, 11));
            p13_du <= signed(resize(v_bu, 11)) - signed(resize(v_au, 11));
            p13_dv <= signed(resize(v_bv, 11)) - signed(resize(v_av, 11));
            p13_k <= p12_k;
            -- 14: (B - A) * key in two halves (key bits 1:0 and 4:2)
            p14_ay <= p13_ay; p14_au <= p13_au; p14_av <= p13_av;
            p14_sy <= resize(p13_dy * signed('0' & p13_k(1 downto 0)), 16);
            p14_su <= resize(p13_du * signed('0' & p13_k(1 downto 0)), 16);
            p14_sv <= resize(p13_dv * signed('0' & p13_k(1 downto 0)), 16);
            p14_ty <= resize(p13_dy * signed('0' & p13_k(4 downto 2)), 16);
            p14_tu <= resize(p13_du * signed('0' & p13_k(4 downto 2)), 16);
            p14_tv <= resize(p13_dv * signed('0' & p13_k(4 downto 2)), 16);
            -- 15 -> s_*16: A + (B - A) key / 16; black outside the generated avid
            v_r := resize(p14_sy, 17) + shift_left(resize(p14_ty, 17), 2);
            if av(14) = '0' then s_y16 <= to_unsigned(64, 10);
            else v_r := signed(resize(p14_ay, 17)) + shift_right(v_r, 4); s_y16 <= unsigned(v_r(9 downto 0)); end if;
            v_r := resize(p14_su, 17) + shift_left(resize(p14_tu, 17), 2);
            if av(14) = '0' then s_u16 <= to_unsigned(512, 10);
            else v_r := signed(resize(p14_au, 17)) + shift_right(v_r, 4); s_u16 <= unsigned(v_r(9 downto 0)); end if;
            v_r := resize(p14_sv, 17) + shift_left(resize(p14_tv, 17), 2);
            if av(14) = '0' then s_v16 <= to_unsigned(512, 10);
            else v_r := signed(resize(p14_av, 17)) + shift_right(v_r, 4); s_v16 <= unsigned(v_r(9 downto 0)); end if;
            s_bah <= s_bah(6 downto 0) & av(14);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [F] Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent
    -- 8-sums, resynced to neutral once 8 blank samples are in), luma [1 2 1]/4
    -- at the same centre, luma 13/16, the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            yd(1) <= s_y16;
            for k in 2 to 5 loop yd(k) <= yd(k - 1); end loop;
            -- 17: chroma sums ; luma [1 2 1]
            if s_bah = "00000000" then
                s_bau <= to_unsigned(1024, 11); s_bav <= to_unsigned(1024, 11);
            else
                s_bau <= s_bau + s_u16(9 downto 2) - unsigned(s_fa(15 downto 8));
                s_bav <= s_bav + s_v16(9 downto 2) - unsigned(s_fa(7 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_s := resize(yd(5), 12) + shift_left(resize(yd(4), 12), 1) + resize(yd(3), 12);
            s_y17 <= v_s(11 downto 2);
            -- 18: chroma out ; luma 13/16
            v_s := resize(s_bau, 12) + s_baud; s_u18 <= v_s(11 downto 2);
            v_s := resize(s_bav, 12) + s_bavd; s_v18 <= v_s(11 downto 2);
            if s_y17 > 64 then v_dl := s_y17 - 64; else v_dl := (others => '0'); end if;
            s_y18 <= s_y17 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            -- 19: spare register (the latency is a multiple of 4)
            s_y19 <= s_y18; s_u19 <= s_u18; s_v19 <= s_v18;
            -- 20: blanking gate
            if av(19) = '1' then
                s_y20 <= s_y19; s_u20 <= s_u19; s_v20 <= s_v19;
            else
                s_y20 <= to_unsigned(64, 10); s_u20 <= to_unsigned(512, 10); s_v20 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y20);
    data_out.u       <= std_logic_vector(s_u20);
    data_out.v       <= std_logic_vector(s_v20);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= av(C_LAT);

end architecture kikuchi;
