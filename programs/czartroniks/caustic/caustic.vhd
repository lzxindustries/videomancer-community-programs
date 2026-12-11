-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Caustic v0.1.1 -- Patchbay: the net of light on the floor of a swimming pool, worked out from the water.
--
-- The patch:
--   four ramp VCOs (phase accumulators) at different angles and wavelengths, each drifting at its own rate
--     (deep-water dispersion); two slow LFOs swing the wind and send gusts through the chop
--   each VCO's cosine (a slope bus, scaled by Depth x its weight) phase-modulates the same four VCOs, twice:
--     the refraction (where the light lands).  Worked out in the frame of wave 1, where every mixing
--     coefficient is a constant (shift-adds); Wind and Period only reach the VCO increments.  One pass unit
--     does both passes, alternating clocks: pass 1 and pass 2 of every even pixel; the odd pixels' landing
--     phases are halfway between their neighbours' (the refraction is the smoothest term)
--   the four sines (curvature buses) -> the squeeze det = (S - R)(S + R), S = g - sum b / 2, R = |sum b_i
--     (cos 2d_i, sin 2d_i)| / 2 (alpha max + beta min) -> log2 |S - R| + log2 |S + R| (leading one + a 16-entry
--     mantissa table) -> minus a per-line offset that follows Depth (and the Sloped bottom) -> seven
--     colourizer steps (or the camera ladder)
--   the floor: a tile ramp pair bent by 0.3 tile per turn of the pass-2 slope (rotated to the screen by the
--     wind) -> a comparator pair draws the grout (a 2-px core, soft to 3 px); Mosaic: tiles x 4, straight,
--     one camera tone per tile
--   camera luma -> 8-px cells x gain -> vertical slew -> two horizontal slews -> 5 tone levels (kikuchi's
--     filter-then-quantise), read through a +-15 px tap that follows the slope (the subject wobbles)
--   edge keyer (a dark line on every change of the colour index, drawn one row late through an index line RAM
--     so a single row of light is never left between two lines), colourizer RAM with the darkening built in
--
--   K1  Wind     turns the whole wave set, all the way round
--   K2  Chop     the shortest wave's weight: glassy swell .. small bright cells
--   K3  Period   all four wavelengths together (exponential)
--   K4  Tiles    floor tile size (exponential); Mosaic tiles are a quarter of it
--   K5  Speed    bipolar, +-24 deadband: the waves run one way or the other (the LFOs never stop)
--   K6  Camera   gain on the filtered tone before the cut (0 % = the bare net = a black input)
--   S7  Bottom   Flat / Sloped        S8  Waves  Pool / River     S9  Water  Blue / Gold
--   S10 Floor    Tiles / Mosaic       S11 Source Video / Osc
--   P12 DEPTH    0.9 (soft pools) .. 3.2 (45 %, the net) .. 8.0 (rosettes and filigree); SD capped at 5.5
--
-- Engine: Hardline flute's microcoded engine (caustic.py assembles it), started at every vblank zone after the
--   table builder (8 sine tables, 256 x 11 bits, cA_i sin from the field before's amplitudes: 4 for the passes,
--   4 a quarter turn on for the curvature); per line it writes the next line's phases, tile row and g / offset.
--   Generated avid; one latency (48) in all modes; virtual 1080-line coordinates; output conditioning (chroma
--   [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 and 13/16) and the blanking gate.  Colours in the hardware convention.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.caustic_pkg.all;
use work.all;

architecture caustic of program_top is
    constant C_LAT : integer := 48;   -- = processing_delay_clks: the output syncs (hsync / vsync / field latency)
    -- the output avid tap: the generated avid of the pixel whose filtered colour leaves now (the conditioning's
    -- centre is 4 pixels behind the colour stage).  The syncs leave 8 clocks after the old 40, the avid 4 after:
    -- the window then opens on the picture's first column (no black strip at the left), and the hsync -> avid
    -- start moves by 4, an even count, so the U/V pairing parity is unchanged.
    constant C_AO  : integer := 44;

    -- [A] timing-ID steps: virtual lines per real line (Q8), half virtual px per real px (kikuchi's)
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
    -- log mantissa: 16 log2(1 + (m + 0.5) / 16)
    function f_logm(m : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(m) is
            when 0 => return to_unsigned(1, 5);   when 1 => return to_unsigned(2, 5);
            when 2 => return to_unsigned(3, 5);   when 3 => return to_unsigned(5, 5);
            when 4 => return to_unsigned(6, 5);   when 5 => return to_unsigned(7, 5);
            when 6 => return to_unsigned(8, 5);   when 7 => return to_unsigned(9, 5);
            when 8 => return to_unsigned(10, 5);  when 9 => return to_unsigned(11, 5);
            when 10 => return to_unsigned(12, 5); when 11 => return to_unsigned(13, 5);
            when 12 => return to_unsigned(13, 5); when 13 => return to_unsigned(14, 5);
            when 14 => return to_unsigned(15, 5); when others => return to_unsigned(16, 5);
        end case;
    end function;

    function b2u(b : std_logic) return unsigned is
        variable r : unsigned(0 downto 0);
    begin
        r(0) := b;
        return r;
    end function;

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- [A] timing / zone / width / generated avid (kikuchi's)
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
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
    signal av : std_logic_vector(0 to C_AO) := (others => '0');    -- av(k): the generated avid k clocks back

    -- [B] switches (field latched)
    signal s_slo, s_riv, s_gold, s_mos, s_osc, s_sd : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [C] the engine (Hardline flute's, one 1024 x 16 ROM: code 0 .. 767, table 768 .. 1023)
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
    constant OP_SPC  : std_logic_vector(3 downto 0) := x"F";      -- 0 return, 1 halt, 2 wait for a line
    signal rf_ram : t_c_ca_rfi := C_CA_RFI;
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_q  : std_logic_vector(31 downto 0) := (others => '0');
    signal rom_q : std_logic_vector(15 downto 0) := x"F001";
    signal e_run : std_logic := '0';
    signal e_ph  : unsigned(1 downto 0) := "11";
    signal e_pc, e_lr : unsigned(9 downto 0) := (others => '0');
    signal e_irf : std_logic_vector(15 downto 0) := x"F001";
    signal x_mul, x_shr, x_halt, x_out, x_st, x_wait : std_logic := '0';
    signal x_gate, x_subr, x_shift, x_cz : std_logic := '0';
    signal e_acc, e_b : signed(36 downto 0) := (others => '0');
    signal e_cnt : unsigned(4 downto 0) := (others => '0');
    signal e_out : std_logic;
    signal e_lpend : std_logic := '0';
    signal w_in  : signed(16 downto 0);
    signal r_ex_a : unsigned(7 downto 0) := (others => '0');

    -- engine outputs
    type t_u16x4 is array (0 to 3) of unsigned(15 downto 0);
    signal r_kx  : t_u16x4 := (others => (others => '0'));
    signal r_py  : t_u16x4 := (others => (others => '0'));
    signal r_tkx : unsigned(15 downto 0) := (others => '0');
    signal r_tx0 : unsigned(23 downto 0) := (others => '0');
    signal r_tys, r_tyl : unsigned(23 downto 0) := (others => '0');
    signal r_c11, r_c12, r_c21, r_c22 : signed(6 downto 0) := (others => '0');
    type t_u12x4 is array (0 to 3) of unsigned(11 downto 0);
    signal r_cc  : t_u12x4 := (others => (others => '0'));
    signal r_gs, r_gl : unsigned(11 downto 0) := to_unsigned(326, 12);
    signal r_os, r_ol : unsigned(10 downto 0) := to_unsigned(267, 11);
    signal r_hwx, r_hwy : unsigned(11 downto 0) := (others => '0');
    signal r_hex, r_hey : unsigned(11 downto 0) := (others => '0');
    signal r_gc  : unsigned(5 downto 0) := (others => '0');
    signal r_newrow, r_first : std_logic := '1';

    -- [D] table builder (at the zone start, before the engine): 2 clocks a word (12 x 6 multiplier, two halves)
    signal b_run : std_logic := '0';
    signal b_cnt : unsigned(10 downto 0) := (others => '0');
    signal b_v1, b_v2, b_v3, b_w4 : std_logic := '0';
    signal b_h1, b_h2, b_h3 : std_logic := '0';
    signal b_j1  : unsigned(1 downto 0) := (others => '0');
    signal b_s   : unsigned(11 downto 0) := (others => '0');
    signal b_m6  : unsigned(5 downto 0) := (others => '0');
    signal b_pp, b_acc : unsigned(17 downto 0) := (others => '0');
    signal b_p   : unsigned(23 downto 0) := (others => '0');
    signal b_wc  : unsigned(9 downto 0) := (others => '0');

    type t_tab is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_q8 is array (0 to 7) of std_logic_vector(15 downto 0);
    type t_a8 is array (0 to 7) of unsigned(7 downto 0);
    signal tq   : t_q8 := (others => (others => '0'));
    signal tra  : t_a8;
    signal twa_p, twa_f : unsigned(7 downto 0) := (others => '0');
    signal twd  : std_logic_vector(15 downto 0) := (others => '0');
    signal twe  : std_logic_vector(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [E] the pixel engine
    type t_u10x4 is array (0 to 3) of unsigned(9 downto 0);
    type t_s12x4 is array (0 to 3) of signed(11 downto 0);
    type t_s11x4 is array (0 to 3) of signed(10 downto 0);
    signal p1   : t_u16x4 := (others => (others => '0'));
    signal par0 : std_logic := '0';
    signal u_sg, f_sg : std_logic_vector(3 downto 0) := (others => '0');
    signal u_t  : t_s12x4 := (others => (others => '0'));
    signal gxa, gxb, gxc, gya, gyb, gyc, gx, gy : signed(15 downto 0) := (others => '0');
    signal d1a, d1b, d2a, d2b, d3a, gxq, d1, d2, d0q, d3q : unsigned(13 downto 0) := (others => '0');
    signal ph, f3_a, f3_b, f3_i : t_u10x4 := (others => (others => '0'));
    signal bb   : t_s11x4 := (others => (others => '0'));
    -- squeeze
    signal q_tr, q_rx, q_ryp, q_ryq, q_ry, q_rx2 : signed(12 downto 0) := (others => '0');
    signal q_s, q_s22, q_s23, q_s24 : signed(12 downto 0) := (others => '0');
    signal q_mx, q_mn, q_mx23 : unsigned(11 downto 0) := (others => '0');
    signal q_r2, q_rr : unsigned(12 downto 0) := (others => '0');
    signal q_u, q_w : signed(13 downto 0) := (others => '0');
    signal q_au, q_aw : unsigned(12 downto 0) := (others => '0');
    signal q_eu, q_ew : unsigned(3 downto 0) := (others => '0');
    signal q_lu, q_lw : unsigned(7 downto 0) := (others => '0');
    signal q_vv : signed(11 downto 0) := (others => '0');
    signal q_b7 : unsigned(2 downto 0) := (others => '0');
    signal q_b4 : unsigned(1 downto 0) := (others => '0');
    -- floor
    signal f_gx9 : signed(8 downto 0) := (others => '0');
    signal f_gy8 : signed(7 downto 0) := (others => '0');
    signal f_ma, f_mb : signed(14 downto 0) := (others => '0');
    signal f_bx, f_by : signed(15 downto 0) := (others => '0');
    signal f_tx, f_fx : unsigned(23 downto 0) := (others => '0');
    signal f_fy : unsigned(15 downto 0) := (others => '0');
    signal f_dx, f_dx17, f_dy : unsigned(14 downto 0) := (others => '0');
    signal f_col16 : unsigned(7 downto 0) := (others => '0');
    type t_gl is array (18 to 29) of unsigned(1 downto 0);
    signal f_gl : t_gl := (others => (others => '0'));
    -- camera tap (+-15 px) and Mosaic tile store
    type t_co is array (13 to 26) of signed(4 downto 0);
    signal c_co : t_co := (others => (others => '0'));
    type t_ring is array (0 to 255) of std_logic_vector(3 downto 0);
    signal ring : t_ring := (others => (others => '0'));
    attribute no_rw_check of ring : signal is true;
    signal c_wp, c_rp : unsigned(7 downto 0) := (others => '0');
    signal c_ra : unsigned(7 downto 0) := (others => '0');
    signal c_rq : std_logic_vector(3 downto 0) := (others => '0');
    signal c_lv : unsigned(2 downto 0) := (others => '0');
    signal mo_ram : t_ring := (others => (others => '0'));
    attribute no_rw_check of mo_ram : signal is true;
    signal mo_q : std_logic_vector(3 downto 0) := (others => '0');
    signal mo_wa : unsigned(7 downto 0) := (others => '0');
    signal mo_wd : unsigned(1 downto 0) := (others => '0');
    signal mo_we : std_logic := '0';
    type t_tl is array (18 to 29) of unsigned(1 downto 0);
    signal mo_tl : t_tl := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- [S] source (kikuchi's camera filter and Osc)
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
    signal s_gm    : unsigned(16 downto 0) := (others => '0');
    signal s_cur, s_old, s_old2, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(15 downto 0) := (others => '0');
    signal s_lev   : unsigned(2 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [P] index, keyer, colourizer
    signal k_idx : unsigned(4 downto 0) := (others => '0');
    signal k_gl  : unsigned(1 downto 0) := (others => '0');
    signal k_x   : unsigned(10 downto 0) := (others => '0');
    signal k_i31, k_i32 : unsigned(4 downto 0) := (others => '0');
    signal k_d32, k_d33, k_d34 : unsigned(4 downto 0) := (others => '0');
    signal k_g31, k_g32 : unsigned(1 downto 0) := (others => '0');
    signal k_dg32, k_dg33, k_dg34 : unsigned(1 downto 0) := (others => '0');
    signal k_eh32, k_eh33, k_eh34 : std_logic := '0';
    signal k_z31, k_cn32, k_v33, k_s33 : std_logic := '0';
    signal k_c32 : std_logic_vector(2 downto 0) := (others => '0');
    signal k_top, k_topl : std_logic := '0';
    signal k_kl34 : unsigned(1 downto 0) := (others => '0');
    -- the index line RAM: {index, c(row), c(row - 1), c(row - 2), grout level}, c = the index differs from the
    -- row above's
    type t_dl is array (0 to 2047) of std_logic_vector(9 downto 0);
    signal dl : t_dl := (others => (others => '0'));
    attribute no_rw_check of dl : signal is true;
    signal dl_q, dl_wd : std_logic_vector(9 downto 0) := (others => '0');
    signal dl_wa : unsigned(10 downto 0) := (others => '0');
    signal dl_we : std_logic := '0';
    signal c_pa  : unsigned(7 downto 0) := (others => '0');
    signal c_q   : std_logic_vector(31 downto 0) := (others => '0');
    signal s_y37 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u37, s_v37 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- [F] output conditioning (kikuchi's)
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
    signal s_y38, s_y39, s_u39, s_v39 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y40 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u40, s_v40 : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

    ---------------------------------------------------------------------------
    -- RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    g_tab : for t in 0 to 7 generate
        signal ram : t_tab := (others => (others => '0'));
        attribute no_rw_check of ram : signal is true;
    begin
        p_t : process(clk)
        begin
            if rising_edge(clk) then
                tq(t) <= ram(to_integer(tra(t)));
                if twe(t) = '1' then
                    if t < 4 then ram(to_integer(twa_p)) <= twd; else ram(to_integer(twa_f)) <= twd; end if;
                end if;
            end if;
        end process p_t;
    end generate;
    -- pass tables: p1 (pass 1) on even clocks, ph (= pass 1's landing phase) on odd; curvature tables: the even
    -- pixel's final phase on odd clocks, the odd pixel's (halfway) on even
    g_tra : for i in 0 to 3 generate
        tra(i)     <= p1(i)(14 downto 7) when par0 = '0' else ph(i)(8 downto 1);
        tra(4 + i) <= f3_b(i)(8 downto 1) when par0 = '1' else f3_i(i)(8 downto 1);
    end generate;

    p_lbram : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lbram;

    p_ring : process(clk)
    begin
        if rising_edge(clk) then
            c_rq <= ring(to_integer(c_ra));
            ring(to_integer(c_wp)) <= '0' & std_logic_vector(s_lev);
        end if;
    end process p_ring;

    p_moram : process(clk)
    begin
        if rising_edge(clk) then
            mo_q <= mo_ram(to_integer(f_col16));
            if mo_we = '1' then mo_ram(to_integer(mo_wa)) <= "00" & std_logic_vector(mo_wd); end if;
        end if;
    end process p_moram;

    -- read at the column of stage 30, written three columns behind (never the same address in one clock)
    p_dlram : process(clk)
    begin
        if rising_edge(clk) then
            dl_q <= dl(to_integer(k_x));
            if dl_we = '1' then dl(to_integer(dl_wa)) <= dl_wd; end if;
        end if;
    end process p_dlram;

    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            c_q <= C_CA_PAL(to_integer(c_pa));
        end if;
    end process p_pal;

    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= cring(to_integer(s_dr));
            cring(to_integer(s_dp)) <= std_logic_vector(s_u37(9 downto 2)) & std_logic_vector(s_v37(9 downto 2));
            s_fa <= s_qa;
        end if;
    end process p_cring;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] SWITCHES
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
                s_slo  <= registers_in(6)(0);
                s_riv  <= registers_in(6)(1);
                s_gold <= registers_in(6)(2);
                s_mos  <= registers_in(6)(3);
                s_osc  <= registers_in(6)(4);
                s_xs   <= s_xsr;
                if s_xsr = 4 then s_sd <= '1'; else s_sd <= '0'; end if;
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
            av(1 to C_AO) <= av(0 to C_AO - 1);
        end if;
    end process p_ctrl;

    av(0) <= g_avid;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (kikuchi's: parity-locked start 3/4 clocks after the
    -- source's avid rise, field-latched width)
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
    -- [D] TABLE BUILDER: at every zone start, 256 entries x 4 waves from the
    -- amplitudes the engine wrote in the field before (2 clocks a word: the
    -- 12 x 6 multiplier takes the amplitude's low half, then its high half);
    -- then the engine starts.  T = cA_j sin >> 12 into the pass table j at e and
    -- the curvature table 4 + j a half turn on (e xor 128): its read address is
    -- the phase minus a quarter turn with the sign fixed apart.
    ---------------------------------------------------------------------------
    p_bld : process(clk)
        variable v_m : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_zgo = '1' then
                b_run <= '1'; b_cnt <= (others => '0');
            elsif b_run = '1' then
                b_cnt <= b_cnt + 1;
                if b_cnt = 2047 then b_run <= '0'; end if;
            end if;
            -- 1: ROM word (address issued in p_eng); 2: sine, the amplitude's half
            b_v1 <= b_run; b_h1 <= b_cnt(0); b_j1 <= b_cnt(2 downto 1);
            b_v2 <= b_v1;  b_h2 <= b_h1;
            b_s  <= unsigned(rom_q(11 downto 0));
            v_m  := r_cc(to_integer(b_j1));
            if b_h1 = '0' then b_m6 <= v_m(5 downto 0); else b_m6 <= v_m(11 downto 6); end if;
            -- 3: half product; 4: the product (low half, then low + high x 64)
            b_v3 <= b_v2; b_h3 <= b_h2;
            b_pp <= b_s * b_m6;
            b_w4 <= b_v3 and b_h3;
            if b_h3 = '0' then
                b_acc <= b_pp;
            else
                b_p <= resize(b_acc, 24) + shift_left(resize(b_pp, 24), 6);
            end if;
            -- 5: write
            twe <= (others => '0');
            if s_zgo = '1' then
                b_wc <= (others => '0');
            elsif b_w4 = '1' then
                b_wc  <= b_wc + 1;
                twa_p <= b_wc(9 downto 2);
                twa_f <= b_wc(9 downto 2) xor x"80";
                twd   <= "00000" & std_logic_vector(b_p(22 downto 12));
                case to_integer(b_wc(1 downto 0)) is
                    when 0      => twe(0) <= '1'; twe(4) <= '1';
                    when 1      => twe(1) <= '1'; twe(5) <= '1';
                    when 2      => twe(2) <= '1'; twe(6) <= '1';
                    when others => twe(3) <= '1'; twe(7) <= '1';
                end case;
            end if;
        end if;
    end process p_bld;

    ---------------------------------------------------------------------------
    -- [C] THE ENGINE (Hardline flute's).  Three clocks per micro-op (ROM word,
    -- operand, execute); serial 18 x 18 multiply and shift.  WAIT holds it until
    -- the next line start (one pending start is remembered).
    ---------------------------------------------------------------------------
    with e_irf(3 downto 0) select w_in <=
        signed(resize(s_ys, 17))            when x"8",
        signed(resize(s_xs, 17))            when x"9",
        resize(signed(rom_q), 17)           when x"B",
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
        variable v_ra  : unsigned(9 downto 0);
        variable v_e   : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_op := e_irf(15 downto 12);
            v_arg := e_irf(11 downto 0);
            v_fetch := '0';
            if e_ph = "00" then
                rf_q <= rf_ram(to_integer(unsigned(rom_q(7 downto 0))));
            end if;
            if e_run = '1' and e_ph = "10" and x_st = '1' then
                rf_ram(to_integer(unsigned(e_irf(7 downto 0)))) <= std_logic_vector(e_acc(31 downto 0));
            end if;
            if g_start = '1' then e_lpend <= '1'; end if;

            if s_zgo = '1' then
                e_run <= '0'; e_lpend <= '0';
            elsif b_run = '1' and b_cnt = 2047 then
                e_run <= '1'; e_pc <= (others => '0'); e_ph <= "11";
            elsif e_run = '1' then
                case e_ph is
                    when "11" =>
                        v_fetch := '1';
                        e_ph <= "00";
                    when "00" =>
                        e_irf <= rom_q;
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
                            when "001"  => v_cond := s_riv;
                            when "010"  => v_cond := s_mos;
                            when "011"  => v_cond := s_slo;
                            when others => v_cond := s_sd;
                        end case;
                        v_cond := v_cond xor v_arg(3);
                        if v_op = OP_SKIP and v_cond = '1' then e_pc <= e_pc + 2;
                        elsif v_op = OP_JMP then e_pc <= unsigned(v_arg(9 downto 0));
                        elsif v_op = OP_CALL then e_pc <= unsigned(v_arg(9 downto 0)); e_lr <= e_pc + 1;
                        elsif v_op = OP_SPC and v_arg(1 downto 0) = "00" then e_pc <= e_lr;
                        else e_pc <= e_pc + 1; end if;
                        x_mul <= '0'; x_shr <= '0'; x_halt <= '0'; x_out <= '0'; x_st <= '0'; x_wait <= '0';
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
                            when OP_SPC  => x_halt <= v_arg(0); x_wait <= v_arg(1);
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
                        if x_wait = '1' then
                            if e_lpend = '1' and g_start = '0' then e_lpend <= '0'; else v_last := '0'; end if;
                        end if;
                        if x_halt = '1' then e_run <= '0'; end if;
                        if v_shift = '1' then e_acc <= v_sum(36) & v_sum(36 downto 1);
                        elsif x_wait = '0' then e_acc <= v_sum; end if;
                        if v_last = '1' then
                            v_fetch := '1';
                            e_ph <= "00";
                        end if;
                end case;
            end if;
            -- the one ROM: the builder's sine, else the next micro-op, else the engine's table word
            if b_run = '1' then
                v_e := b_cnt(10 downto 3);
                if v_e(7) = '1' then v_e := '0' & not v_e(6 downto 0); else v_e := '0' & v_e(6 downto 0); end if;
                v_ra := "11" & v_e;
            elsif v_fetch = '1' then
                v_ra := e_pc;
            else
                v_ra := "11" & r_ex_a;
            end if;
            rom_q <= C_CA_ROM(to_integer(v_ra));

            -- outputs
            if e_out = '1' then
                case to_integer(unsigned(e_irf(4 downto 0))) is
                    when 0      => r_ex_a <= unsigned(e_acc(7 downto 0));
                    when 1      => r_kx(0) <= unsigned(e_acc(15 downto 0));
                    when 2      => r_kx(1) <= unsigned(e_acc(15 downto 0));
                    when 3      => r_kx(2) <= unsigned(e_acc(15 downto 0));
                    when 4      => r_kx(3) <= unsigned(e_acc(15 downto 0));
                    when 5      => r_py(0) <= unsigned(e_acc(15 downto 0));
                    when 6      => r_py(1) <= unsigned(e_acc(15 downto 0));
                    when 7      => r_py(2) <= unsigned(e_acc(15 downto 0));
                    when 8      => r_py(3) <= unsigned(e_acc(15 downto 0));
                    when 9      => r_tkx <= unsigned(e_acc(15 downto 0));
                    when 10     => r_tx0 <= unsigned(e_acc(23 downto 0));
                    when 11     => r_tys <= unsigned(e_acc(23 downto 0));
                    when 12     => r_c11 <= e_acc(6 downto 0); r_c12 <= e_acc(14 downto 8);
                    when 13     => r_c21 <= e_acc(6 downto 0); r_c22 <= e_acc(14 downto 8);
                    when 14     => r_cc(0) <= unsigned(e_acc(11 downto 0)); r_cc(1) <= unsigned(e_acc(23 downto 12));
                    when 15     => r_cc(2) <= unsigned(e_acc(11 downto 0)); r_cc(3) <= unsigned(e_acc(23 downto 12));
                    when 17     => r_gs <= unsigned(e_acc(11 downto 0)); r_os <= unsigned(e_acc(22 downto 12));
                    when 18     => r_hwx <= unsigned(e_acc(11 downto 0)); r_hwy <= unsigned(e_acc(23 downto 12));
                    when 19     => r_gc <= unsigned(e_acc(5 downto 0));
                    when others => null;
                end case;
            end if;
            -- the staged per-line values go live at the line start; a new tile row (Mosaic's tile store)
            if g_start = '1' then
                r_gl <= r_gs; r_ol <= r_os; r_tyl <= r_tys;
                if r_tys(23 downto 16) /= r_tyl(23 downto 16) or r_first = '1' then r_newrow <= '1';
                else r_newrow <= '0'; end if;
                r_first <= '0';
            end if;
            if s_zgo = '1' then r_first <= '1'; end if;
        end if;
    end process p_eng;

    ---------------------------------------------------------------------------
    -- [E] THE PIXEL ENGINE (stage k = av(k)).  0: phases.  The pass unit (U1 ..
    -- U7, seven clocks): table words, signed slopes, G' (frame of wave 1) in two
    -- levels, dP in two, the landing phase = base + dP.  Pass 1 of an even pixel
    -- enters on an even clock (address p1), its landing phase comes out seven
    -- clocks later on an odd one and enters again as pass 2 (address ph); pass 2
    -- comes out on an even clock (14).  The odd pixels' final phases are halfway
    -- between their neighbours'.  17: curvature table address; 18: words; 19: b;
    -- 20-29: the squeeze to the band.  Floor 12-18 and the camera tap from
    -- pass 2's G' (held for the pixel pair).
    ---------------------------------------------------------------------------
    p_pe : process(clk)
        variable v_q  : signed(11 downto 0);
        variable v_qb : signed(10 downto 0);
        variable v_t0, v_t1, v_t2, v_t3 : signed(15 downto 0);
        variable v_g, v_h, v_s3, v_s4, v_s6, v_y3 : signed(15 downto 0);
        variable v_kx, v_b : unsigned(9 downto 0);
        variable v_d  : signed(9 downto 0);
        variable v_b0, v_b1, v_b2, v_b3 : signed(12 downto 0);
        variable v_ax, v_ay : unsigned(11 downto 0);
        variable v_au, v_aw : unsigned(12 downto 0);
        variable v_e  : unsigned(3 downto 0);
        variable v_sh : unsigned(12 downto 0);
        variable v_ll : unsigned(8 downto 0);
        variable v_n  : unsigned(2 downto 0);
        variable v_c  : signed(8 downto 0);
        variable v_ca, v_cb : signed(6 downto 0);
    begin
        if rising_edge(clk) then
            ------------------------------------------------------------ 0: phases, the pixel's parity
            for i in 0 to 3 loop
                if g_start = '1' then p1(i) <= r_py(i); else p1(i) <= p1(i) + r_kx(i); end if;
            end loop;
            if g_start = '1' then par0 <= '0'; else par0 <= not par0; end if;
            ------------------------------------------------------------ the pass unit
            for i in 0 to 3 loop
                -- U1: the word's sign (the address is muxed outside: p1 even, ph odd); U2: signed slope T
                if par0 = '0' then u_sg(i) <= p1(i)(15); else u_sg(i) <= ph(i)(9); end if;
                v_q := signed(resize(unsigned(tq(i)(10 downto 0)), 12));
                if u_sg(i) = '1' then u_t(i) <= not v_q; else u_t(i) <= v_q; end if;
            end loop;
            -- U3: G'x = 4T0 - 2T1 + T1/4 - 2T2 + T2/2 + T3 ; G'y = 2T1 - 2T2 + T1 - T2/2 + T3 - T2/4
            -- (pairs of different signals only: no self-adds); U4: the sums of three
            v_t0 := resize(u_t(0), 16); v_t1 := resize(u_t(1), 16); v_t2 := resize(u_t(2), 16); v_t3 := resize(u_t(3), 16);
            gxa <= shift_left(v_t0, 2) - shift_left(v_t1, 1);
            gxb <= shift_right(v_t1, 2) - shift_left(v_t2, 1);
            gxc <= shift_right(v_t2, 1) + v_t3;
            gya <= shift_left(v_t1, 1) - shift_left(v_t2, 1);
            gyb <= v_t1 - shift_right(v_t2, 1);
            gyc <= v_t3 - shift_right(v_t2, 2);
            gx <= gxa + gxb + gxc;
            gy <= gya + gyb + gyc;
            -- U5, U6: dP (2^-14 turns, mod 1 turn): d0 = -G'x ; d1 = G'x (1/2 + 1/16 + 1/64) - G'y ;
            -- d2 = G'x (1/2 + 1/8) + G'y (1 + 1/8) ; d3 = -2 (G'x + G'y)
            v_g := gx; v_h := gy;
            v_s4 := shift_right(v_g, 4); v_s3 := shift_right(v_g, 3); v_s6 := shift_right(v_g, 6);
            v_y3 := shift_right(v_h, 3);
            d1a <= unsigned(v_g(14 downto 1)) + unsigned(v_s4(13 downto 0));
            d1b <= unsigned(v_s6(13 downto 0)) - unsigned(v_h(13 downto 0));
            d2a <= unsigned(v_g(14 downto 1)) + unsigned(v_s3(13 downto 0));
            d2b <= unsigned(v_h(13 downto 0)) + unsigned(v_y3(13 downto 0));
            d3a <= unsigned(v_g(13 downto 0)) + unsigned(v_h(13 downto 0));
            gxq <= unsigned(v_g(13 downto 0));
            d1 <= d1a + d1b; d2 <= d2a + d2b; d0q <= gxq; d3q <= d3a;
            -- U7: landing phase (10 bits) = base + dP; base = the phase 2 px back (pass 1: p1 - 8 kx, an even
            -- clock) or 3 px back (pass 2: p1 - 16 kx, an odd clock)
            for i in 0 to 3 loop
                if par0 = '0' then v_kx := r_kx(i)(12 downto 3); else v_kx := r_kx(i)(11 downto 2); end if;
                v_b := p1(i)(15 downto 6) - v_kx;
                case i is
                    when 0      => ph(0) <= v_b - d0q(13 downto 4);
                    when 1      => ph(1) <= v_b + d1(13 downto 4);
                    when 2      => ph(2) <= v_b + d2(13 downto 4);
                    when others => ph(3) <= v_b - d3q(12 downto 3);
                end case;
            end loop;
            ------------------------------------------------------------ the final phases
            -- 15-17: the even pixels' (ph on even clocks), the odd ones' halfway between (wrapped)
            if par0 = '0' then f3_a <= ph; f3_b <= f3_a; end if;
            for i in 0 to 3 loop
                v_d := signed(f3_a(i) - f3_b(i));
                f3_i(i) <= f3_b(i) + unsigned(shift_right(v_d, 1));
                -- 18: sign of the read a quarter turn back; 19: the curvature b = T / 2 (11 bits signed)
                if par0 = '1' then f_sg(i) <= f3_b(i)(9) xor not f3_b(i)(8);
                else f_sg(i) <= f3_i(i)(9) xor not f3_i(i)(8); end if;
                v_qb := signed(resize(unsigned(tq(4 + i)(10 downto 1)), 11));
                if f_sg(i) = '1' then bb(i) <= not v_qb; else bb(i) <= v_qb; end if;
            end loop;

            ------------------------------------------------------------ the squeeze
            -- 20: tr = sum b ; rx = b0 - b1/2 - b2/2 - b2/32 ; ry's halves (b2 - b1) + (b1 - b2)/8 and b1/64 - b2/32 + b3
            v_b0 := resize(bb(0), 13); v_b1 := resize(bb(1), 13); v_b2 := resize(bb(2), 13); v_b3 := resize(bb(3), 13);
            q_tr  <= (v_b0 + v_b1) + (v_b2 + v_b3);
            q_rx  <= (v_b0 - shift_right(v_b2, 5)) - (shift_right(v_b1, 1) + shift_right(v_b2, 1));
            q_ryp <= (v_b2 - v_b1) + (shift_right(v_b1, 3) - shift_right(v_b2, 3));
            q_ryq <= (shift_right(v_b1, 6) - shift_right(v_b2, 5)) + v_b3;
            -- 21: ry ; S = g - tr / 2
            q_ry  <= q_ryp + q_ryq;
            q_rx2 <= q_rx;
            q_s   <= signed(resize(r_gl, 13)) - shift_right(q_tr, 1);
            -- 22: |rx|, |ry| (ones' complement), max, min
            if q_rx2 < 0 then v_ax := unsigned(not q_rx2(11 downto 0)); else v_ax := unsigned(q_rx2(11 downto 0)); end if;
            if q_ry < 0 then v_ay := unsigned(not q_ry(11 downto 0)); else v_ay := unsigned(q_ry(11 downto 0)); end if;
            if v_ax > v_ay then q_mx <= v_ax; q_mn <= v_ay; else q_mx <= v_ay; q_mn <= v_ax; end if;
            q_s22 <= q_s;
            -- 23-24: R = max(mx, mx - mx/8 + mn/2) / 2
            q_r2 <= resize(q_mx - shift_right(q_mx, 3), 13) + resize(shift_right(q_mn, 1), 13);
            q_mx23 <= q_mx; q_s23 <= q_s22;
            if q_r2 > resize(q_mx23, 13) then q_rr <= q_r2; else q_rr <= resize(q_mx23, 13); end if;
            q_s24 <= q_s23;
            -- 25: S - R, S + R
            q_u <= resize(q_s24, 14) - signed(resize(shift_right(q_rr, 1), 14));
            q_w <= resize(q_s24, 14) + signed(resize(shift_right(q_rr, 1), 14));
            -- 26: magnitudes (ones' complement) and their leading ones
            if q_u < 0 then v_au := unsigned(not q_u(12 downto 0)); else v_au := unsigned(q_u(12 downto 0)); end if;
            if q_w < 0 then v_aw := unsigned(not q_w(12 downto 0)); else v_aw := unsigned(q_w(12 downto 0)); end if;
            v_e := (others => '0');
            for k in 0 to 12 loop if v_au(k) = '1' then v_e := to_unsigned(k, 4); end if; end loop;
            q_eu <= v_e; q_au <= v_au;
            v_e := (others => '0');
            for k in 0 to 12 loop if v_aw(k) = '1' then v_e := to_unsigned(k, 4); end if; end loop;
            q_ew <= v_e; q_aw <= v_aw;
            -- 27: 16 log2 = 16 e + LOGM(the 4 bits below the leading one)
            v_sh := shift_left(q_au, 12 - to_integer(q_eu));
            q_lu <= shift_left(resize(q_eu, 8), 4) + resize(f_logm(v_sh(11 downto 8)), 8);
            v_sh := shift_left(q_aw, 12 - to_integer(q_ew));
            q_lw <= shift_left(resize(q_ew, 8), 4) + resize(f_logm(v_sh(11 downto 8)), 8);
            -- 28: v = offset - L
            v_ll := resize(q_lu, 9) + resize(q_lw, 9);
            q_vv <= signed(resize(r_ol, 12)) - signed(resize(v_ll, 12));
            -- 29: the bands
            v_n := (others => '0');
            if q_vv > -21 then v_n := v_n + 1; end if;
            if q_vv > -4  then v_n := v_n + 1; end if;
            if q_vv > 14  then v_n := v_n + 1; end if;
            if q_vv > 27  then v_n := v_n + 1; end if;
            if q_vv > 41  then v_n := v_n + 1; end if;
            if q_vv > 57  then v_n := v_n + 1; end if;
            q_b7 <= v_n;
            if q_vv > 30 then q_b4 <= "11"; elsif q_vv > 11 then q_b4 <= "10";
            elsif q_vv > -8 then q_b4 <= "01"; else q_b4 <= "00"; end if;

            ------------------------------------------------------------ the floor (from pass 2's G', odd clocks)
            -- 12: G' held for the pair; 13: the bend products (Q.7 coefficients; even clock c11, c12 -> x, odd
            -- clock c21, c22 -> y); 14 / 15: the pair's x bend, its y bend
            if par0 = '1' then f_gx9 <= gx(15 downto 7); f_gy8 <= gy(14 downto 7); end if;
            if par0 = '0' then v_ca := r_c11; v_cb := r_c12; else v_ca := r_c21; v_cb := r_c22; end if;
            f_ma <= v_ca * f_gx9(7 downto 0);
            f_mb <= v_cb * f_gy8;
            if par0 = '1' then f_bx <= resize(f_ma, 16) + resize(f_mb, 16);
            else f_by <= resize(f_ma, 16) + resize(f_mb, 16); end if;
            -- 14: tile x (8.16); 15: + the bend; 16: tile y + the bend; distances to the grout; the tile column
            if av(13) = '1' and av(14) = '0' then f_tx <= r_tx0; else f_tx <= f_tx + r_tkx; end if;
            f_fx <= f_tx + unsigned(shift_left(resize(f_bx, 24), 2));
            f_fy <= r_tyl(15 downto 0) + unsigned(shift_left(f_by, 2));
            if f_fx(15) = '1' then f_dx <= not f_fx(14 downto 0); else f_dx <= f_fx(14 downto 0); end if;
            f_col16 <= f_fx(23 downto 16);
            if f_fy(15) = '1' then f_dy <= not f_fy(14 downto 0); else f_dy <= f_fy(14 downto 0); end if;
            f_dx17 <= f_dx;
            -- 18: grout level (core 2 within 1 px of the joint, so a row line is never one row tall; edge 1 out
            -- to 1.5 px)
            r_hex <= r_hwx + shift_right(r_hwx, 1); r_hey <= r_hwy + shift_right(r_hwy, 1);
            if f_dx17(14 downto 3) < r_hwx or f_dy(14 downto 3) < r_hwy then
                f_gl(18) <= "10";
            elsif f_dx17(14 downto 3) < r_hex or f_dy(14 downto 3) < r_hey then
                f_gl(18) <= "01";
            else
                f_gl(18) <= "00";
            end if;
            f_gl(19 to 29) <= f_gl(18 to 28);

            ------------------------------------------------------------ the camera tap and the tile store
            -- 13: tap offset = clamp(G'x >> 8 (1080 lines) or >> 9, +-15) px; read at 27
            if s_xs = 2 then v_c := resize(f_gx9(8 downto 1), 9); else v_c := resize(f_gx9(8 downto 2), 9); end if;
            if v_c > 15 then c_co(13) <= to_signed(15, 5);
            elsif v_c < -15 then c_co(13) <= to_signed(-15, 5);
            else c_co(13) <= v_c(4 downto 0); end if;
            c_co(14 to 26) <= c_co(13 to 25);
            c_wp <= c_wp + 1;
            c_rp <= c_wp - 24;
            c_ra <= c_rp + unsigned(resize(c_co(26), 8));
            c_lv <= unsigned(c_rq(2 downto 0));
            -- Mosaic: tone 0 / 1 / 2 (levels 0-1, 2, 3-4) per tile column, written on a tile row's first line
            -- (which shows the live tone)
            mo_we <= r_newrow and av(16);
            mo_wa <= f_col16;
            if s_lev >= 3 then mo_wd <= "10"; elsif s_lev = 2 then mo_wd <= "01"; else mo_wd <= "00"; end if;
            if r_newrow = '1' then mo_tl(18) <= mo_wd; else mo_tl(18) <= unsigned(mo_q(1 downto 0)); end if;
            mo_tl(19 to 29) <= mo_tl(18 to 28);
        end if;
    end process p_pe;

    ---------------------------------------------------------------------------
    -- [S] Source: Osc (2-D triangle lattice, drifting) or camera luma
    -- ((Y >> 2) - 16), 8-pixel cells x gain, each cell slewed down the screen
    -- (1/4 a line, the state in the cell store), slewed across (two one-poles,
    -- 1/8 a pixel), cut into 5 levels (kikuchi's filter-then-quantise)
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(13 downto 0);
        variable v_e : signed(16 downto 0);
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
            if s_osc = '1' then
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
            -- 3: gain (sum8 x gain), 4: state += (scaled - state) / 4
            s_gm <= s_sum8 * r_gc;
            s_old2 <= s_old; s_c2 <= s_fcell; s_f2 <= s_f1;
            v_d := signed(resize(s_gm(16 downto 6), 14)) - signed(resize(s_old2, 14));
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

            -- pixel side: the cell stream (the line above's state), two slews across, five levels
            s_lv <= unsigned(s_lb_q(11 downto 0));
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 3);
            s_h1 <= unsigned(v_e(15 downto 0));
            v_e  := signed(resize(s_h1, 17)) - signed(resize(s_h2, 17));
            v_e  := signed(resize(s_h2, 17)) + shift_right(v_e, 3);
            s_h2 <= unsigned(v_e(15 downto 0));
            if s_h2 > 17108 then s_lev <= "100";
            elsif s_h2 > 12417 then s_lev <= "011";
            elsif s_h2 > 8278 then s_lev <= "010";
            elsif s_h2 > 2208 then s_lev <= "001";
            else s_lev <= "000"; end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [P] INDEX, KEYER, COLOURIZER
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_i, v_di : unsigned(4 downto 0);
        variable v_k  : unsigned(2 downto 0);
        variable v_d  : unsigned(1 downto 0);
        variable v_wa : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- 30: colour index: bare net (level 0), the camera ladder (7 + band4 + 2 (level - 1)), or Mosaic
            -- (strands 26, 27 over the tiles 17 + 3 tone + shade); grout lifted where the light is bright
            if s_mos = '1' then
                if q_b7 >= 5 then v_i := to_unsigned(21, 5) + resize(q_b7, 5);
                elsif q_b7 >= 4 then v_i := to_unsigned(19, 5) + shift_left(resize(mo_tl(29), 5), 1) + resize(mo_tl(29), 5);
                elsif q_b7 >= 2 then v_i := to_unsigned(18, 5) + shift_left(resize(mo_tl(29), 5), 1) + resize(mo_tl(29), 5);
                else v_i := to_unsigned(17, 5) + shift_left(resize(mo_tl(29), 5), 1) + resize(mo_tl(29), 5); end if;
            elsif c_lv = 0 then
                v_i := resize(q_b7, 5);
            else
                v_i := to_unsigned(5, 5) + resize(q_b4, 5) + shift_left(resize(c_lv, 5), 1);
            end if;
            k_idx <= v_i;
            if q_b7 >= 5 then k_gl <= "00";
            elsif q_b7 = 4 and f_gl(29) /= "00" then k_gl <= f_gl(29) - 1;
            elsif (q_b7 = 3 or c_lv >= 3) and f_gl(29) /= "00" then k_gl <= "01";   -- bright floor: one level
            else k_gl <= f_gl(29); end if;
            if av(29) = '1' and av(30) = '0' then
                k_x <= (others => '0'); k_topl <= k_top; k_top <= '0';
            else
                k_x <= k_x + 1;
            end if;
            if s_zgo = '1' then k_top <= '1'; end if;
            -- The picture is drawn one row late: the line RAM gives the row above's index (the row shown, d)
            -- while this row (d + 1) is worked out, so the keyer knows the next row.
            -- 31: the RAM word of this column (read at 30)
            k_i31 <= k_idx; k_g31 <= k_gl;
            if k_x = 0 then k_z31 <= '1'; else k_z31 <= '0'; end if;
            -- 32: the row shown (the top row shows itself): its steps c(d), c(d-1), c(d-2) and grout level; the
            -- next row's step c(d+1); the step along the row shown (none at the line start)
            k_i32 <= k_i31; k_g32 <= k_g31;
            if k_topl = '1' then
                v_di := k_i31; k_c32 <= "000"; k_cn32 <= '0'; k_dg32 <= k_g31;
            else
                v_di := unsigned(dl_q(9 downto 5)); k_c32 <= dl_q(4 downto 2); k_dg32 <= unsigned(dl_q(1 downto 0));
                if k_i31 /= unsigned(dl_q(9 downto 5)) then k_cn32 <= '1'; else k_cn32 <= '0'; end if;
            end if;
            k_d32 <= v_di;
            if v_di /= k_d32 and k_z31 = '0' then k_eh32 <= '1'; else k_eh32 <= '0'; end if;
            -- 33: vertical outline = the two rows under a step, plus a single row left between two outlines (and
            -- the outline block around a band one row tall goes to the darkest level: no one-row line either way);
            -- the line RAM write (at 34): this row's word, {index, c(d+1), c(d), c(d-1), grout level}
            k_d33 <= k_d32; k_dg33 <= k_dg32; k_eh33 <= k_eh32;
            k_v33 <= k_c32(2) or k_c32(1) or (k_c32(0) and k_cn32);
            -- a band one row tall here, or one or two rows up (inside the same outline block): the block darkest
            k_s33 <= (k_c32(2) and k_cn32) or (k_c32(1) and k_c32(2)) or (k_c32(0) and k_c32(1));
            dl_we <= av(32);
            v_wa  := k_x - 2;
            dl_wa <= v_wa;
            dl_wd <= std_logic_vector(k_i32) & k_cn32 & k_c32(2) & k_c32(1) & std_logic_vector(k_g32);
            -- 34: key = min(3, eh(x+1) + 2 eh(x) + eh(x-1) + 2 v(x) + s(x))
            k_d34 <= k_d33; k_dg34 <= k_dg33; k_eh34 <= k_eh33;
            v_k := resize(b2u(k_eh32), 3) + shift_left(resize(b2u(k_eh33), 3), 1) + resize(b2u(k_eh34), 3)
                   + shift_left(resize(b2u(k_v33), 3), 1) + resize(b2u(k_s33), 3);
            if v_k > 3 then k_kl34 <= "11"; else k_kl34 <= v_k(1 downto 0); end if;
            -- 35: colour address = water | darkening (max of key and grout) | index
            if k_kl34 > k_dg34 then v_d := k_kl34; else v_d := k_dg34; end if;
            c_pa <= s_gold & v_d & k_d34;
            -- 36: colour ROM; 37: out (black outside the generated avid)
            if av(36) = '0' then
                s_y37 <= to_unsigned(64, 10); s_u37 <= to_unsigned(512, 10); s_v37 <= to_unsigned(512, 10);
            else
                s_y37 <= unsigned(c_q(29 downto 20)); s_u37 <= unsigned(c_q(19 downto 10)); s_v37 <= unsigned(c_q(9 downto 0));
            end if;
            s_bah <= s_bah(6 downto 0) & av(36);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [F] Output conditioning (kikuchi's): chroma [1 2 2 2 2 2 2 2 1]/16 (two
    -- adjacent 8-sums, resynced to neutral once 8 blank samples are in), luma
    -- [1 2 1]/4 at the same centre, luma 13/16, the blanking gate (the avid of
    -- the pixel at the filters' centre, 4 behind the colour stage: av(C_AO - 1))
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            yd(1) <= s_y37;
            for k in 2 to 5 loop yd(k) <= yd(k - 1); end loop;
            -- 38: chroma sums ; luma [1 2 1]
            if s_bah = "00000000" then
                s_bau <= to_unsigned(1024, 11); s_bav <= to_unsigned(1024, 11);
            else
                s_bau <= s_bau + s_u37(9 downto 2) - unsigned(s_fa(15 downto 8));
                s_bav <= s_bav + s_v37(9 downto 2) - unsigned(s_fa(7 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_s := resize(yd(5), 12) + shift_left(resize(yd(4), 12), 1) + resize(yd(3), 12);
            s_y38 <= v_s(11 downto 2);
            -- 39: chroma out ; luma 13/16
            v_s := resize(s_bau, 12) + s_baud; s_u39 <= v_s(11 downto 2);
            v_s := resize(s_bav, 12) + s_bavd; s_v39 <= v_s(11 downto 2);
            if s_y38 > 64 then v_dl := s_y38 - 64; else v_dl := (others => '0'); end if;
            s_y39 <= s_y38 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            -- 40: blanking gate, on the centre pixel's avid
            if av(C_AO - 1) = '1' then
                s_y40 <= s_y39; s_u40 <= s_u39; s_v40 <= s_v39;
            else
                s_y40 <= to_unsigned(64, 10); s_u40 <= to_unsigned(512, 10); s_v40 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y40);
    data_out.u       <= std_logic_vector(s_u40);
    data_out.v       <= std_logic_vector(s_v40);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= av(C_AO);

end architecture caustic;
