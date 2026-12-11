-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Dichroic v0.1.0 -- Acetate: slats of dichroic glass on a light table.  Rows of glass slats turn in a wave that
-- runs up and down from the centre row; the glass's colour IS its angle (a magenta coating face on, salmon, gold
-- and yellow as it tilts, pale near edge-on), two overlapping slats multiply, the eye's slant colours even a rigid
-- slat, and Twist turns each slat along its length into a rainbow helix.
--
--   K1  Angle    how far the wave turns the slats (22 .. 172 deg)
--   K2  Waves    waves across the rows at once (0.2 .. 2.5)
--   K3  Slats    8 .. 42, exponential
--   K4  Coating  Magenta / Green, Cyan / Red, Gold / Blue, Rainbow
--   K5  Wave     bipolar speed and direction of the wave (still in the centre)
--   K6  Camera   how far the picture turns the slats
--   S7  Glide    eases Angle, Slats and the slider     S8 Shape  Rows / Columns
--   S9  Light    Transmit (light table) / Reflect (on black)
--   S10 Edge     Clean / Leaded                        S11 Source  Video / Osc
--   P12 TWIST    rigid slats .. a rainbow helix per slat
--
-- (The approved design had a Fan of vanes round a hub as its default; it did not fit the HX4K next to the coating
-- path and the sequencer, so this is the stated fallback: Louver alone, with S8 turning the rows into columns.)
--
-- Engine (the integer model .acetate_work/rb_dichroic/imodel.py is the spec, bit for bit):
--   per field (the vblank zone): a sequencer on one serial multiplier: the glides, the knob curves (33-knot ROM
--     lerps), the wave phase in real time, the per-field constants, the slat table (each slat's {side, angle} from
--     the quarter-sine ROM, the slat below and above per address) and the coating table (512 entries lerped from
--     64 knots of dichroic.py's spectral model, two copies: one per slat test).
--   per pixel: the slat coordinate q (per row, or per pixel for Columns), the distance along the slat (the eye's
--     slant) and the twist T (per pixel, or per row).  The slat under the pixel and its neighbour: angle + twist +
--     camera, folded to a quarter; the slab ROM (half-height, slope, glass edge, log-cos index); the coverage in
--     eighths of a pixel (a windowed shift, the edge strip by its own shifted width); the coating table at log-cos
--     + slant; densities add (edge = 0.6 face + grey), keyline; exp ROMs (Transmit = 10^-d, Reflect = 1 - 10^-d);
--     the matrix; output conditioning; the blanking gate.
--   camera: luma one-pole across, 8-px cells with a vertical slew, x the camera gain per cell, one-pole across: an
--     angle added to every slat there (the wave's amplitude makes room for it); a signal-present flag (field count
--     of lit pixels) so a black input stays the clean wave.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.dichroic_pkg.all;
use work.all;

architecture dichroic of program_top is
    constant C_D0  : integer := 4;    -- the accumulators hold pixel p at p + 4 clocks after the generated avid's start
    constant C_AV  : integer := 34;   -- output avid = generated avid + 34 (stage k = av(C_D0 + k), out = stage 30)
    constant C_LAT : integer := 40;   -- = processing_delay_clks (generated avid starts 6 after the source's)
    constant C_P0  : integer := 11471760;   -- the wave's phase at load: the concept's frame, 9 s in

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- [A] timing / zone / width
    signal s_tid  : integer range 0 to 15 := 13;
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_z4   : unsigned(1 downto 0) := (others => '0');

    -- generated avid (bouquet's)
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(4 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal av : std_logic_vector(0 to C_AV) := (others => '0');

    ---------------------------------------------------------------------------
    -- [B] sequencer
    signal sq_st, sq_mwr, sq_rr, sq_lr : integer range 0 to 127 := 0;
    signal k_g1  : unsigned(12 downto 0) := to_unsigned(460 * 8, 13);     -- power-up = the TOML defaults
    signal k_g3  : unsigned(12 downto 0) := to_unsigned(358 * 8, 13);
    signal k_g12 : unsigned(12 downto 0) := to_unsigned(409 * 8, 13);
    signal k_h2  : unsigned(9 downto 0) := to_unsigned(358, 10);
    signal k_h5  : unsigned(9 downto 0) := to_unsigned(675, 10);
    signal k_h6  : unsigned(9 downto 0) := to_unsigned(1023, 10);
    signal r_cols, r_light, r_lead, r_src : std_logic := '0';
    signal r_z4   : unsigned(1 downto 0) := (others => '0');
    signal r_pres : unsigned(7 downto 0) := (others => '0');
    signal m_a    : unsigned(19 downto 0) := (others => '0');
    signal m_sel  : unsigned(4 downto 0) := (others => '0');
    signal lp_d   : unsigned(15 downto 0) := (others => '0');
    signal m_hi   : unsigned(20 downto 0) := (others => '0');
    signal m_lo   : unsigned(15 downto 0) := (others => '0');
    signal m_cnt  : unsigned(3 downto 0) := (others => '0');
    signal m_go, m_run, m_done : std_logic := '0';
    signal sq_a   : unsigned(8 downto 0) := (others => '0');
    signal sq_q, sq_r : std_logic_vector(15 downto 0) := (others => '0');
    signal lp_base : unsigned(8 downto 0) := (others => '0');
    signal lp_x   : unsigned(9 downto 0) := (others => '0');
    signal lp_dec : std_logic := '0';
    signal lp_a, lp_r : unsigned(15 downto 0) := (others => '0');
    signal q_x    : unsigned(15 downto 0) := (others => '0');
    signal q_om   : unsigned(8 downto 0) := (others => '0');
    signal q_ap   : unsigned(14 downto 0) := (others => '0');
    signal q_n    : unsigned(5 downto 0) := to_unsigned(14, 6);
    signal q_rn, q_step, q_gstep : unsigned(15 downto 0) := (others => '0');
    signal r_P    : unsigned(23 downto 0) := to_unsigned(C_P0, 24);
    -- the pixel path's per-field constants
    signal r_qstep : unsigned(15 downto 0) := (others => '0');
    signal r_q0   : unsigned(21 downto 0) := (others => '0');
    signal r_txs  : unsigned(16 downto 0) := (others => '0');
    signal r_tx0  : signed(27 downto 0) := (others => '0');
    signal r_smax, r_pp : unsigned(10 downto 0) := (others => '0');
    signal r_gc   : unsigned(6 downto 0) := (others => '0');
    signal r_e    : unsigned(2 downto 0) := (others => '0');    -- the window's exponent - 2 (S = 2^e (1 + m/2))
    signal r_m    : std_logic := '0';
    signal r_sv   : unsigned(10 downto 0) := (others => '0');
    type t_u3x4 is array (0 to 3) of unsigned(2 downto 0);
    signal r_ec   : t_u3x4 := (others => (others => '0'));
    signal r_mc   : std_logic_vector(0 to 3) := (others => '0');
    -- the slat loop
    signal vl_j   : unsigned(5 downto 0) := (others => '0');
    signal vl_kk  : signed(7 downto 0) := (others => '0');
    signal vl_neg : std_logic := '0';
    signal vl_ph, vl_g : unsigned(15 downto 0) := (others => '0');
    signal vl_al  : signed(17 downto 0) := (others => '0');
    signal vl_tt  : signed(17 downto 0) := (others => '0');
    signal vl_pp  : unsigned(30 downto 0) := (others => '0');
    -- the control registers, re-registered once beside the logic (timing)
    type t_kin is array (0 to 7) of std_logic_vector(9 downto 0);
    signal r_kin  : t_kin := (others => (others => '0'));
    signal vl_prev : std_logic_vector(15 downto 0) := (others => '0');
    -- the coating table builder
    signal cb_a   : unsigned(5 downto 0) := (others => '0');
    signal cb_f   : unsigned(2 downto 0) := (others => '0');
    signal kn_a   : unsigned(8 downto 0) := (others => '0');
    signal kn_q, kn_r, cb_k0 : std_logic_vector(23 downto 0) := (others => '0');
    type t_u11x3 is array (0 to 2) of unsigned(10 downto 0);
    type t_s9x3 is array (0 to 2) of signed(8 downto 0);
    signal cb_acc : t_u11x3 := (others => (others => '0'));
    signal cb_d   : t_s9x3 := (others => (others => '0'));

    -- tables
    type t_vt is array (0 to 63) of std_logic_vector(31 downto 0);
    signal vt : t_vt := (others => (others => '0'));
    attribute no_rw_check of vt : signal is true;
    signal vt_q   : std_logic_vector(31 downto 0) := (others => '0');
    signal vt_ra, vt_wa : unsigned(5 downto 0) := (others => '0');
    signal vt_we  : std_logic := '0';
    signal vt_wd  : std_logic_vector(31 downto 0) := (others => '0');
    type t_ct is array (0 to 511) of std_logic_vector(23 downto 0);
    signal ct0, ct1 : t_ct := (others => (others => '0'));
    attribute no_rw_check of ct0 : signal is true;
    attribute no_rw_check of ct1 : signal is true;
    type t_slv24x2 is array (0 to 1) of std_logic_vector(23 downto 0);
    signal ct_q   : t_slv24x2 := (others => (others => '0'));
    type t_u9x2 is array (0 to 1) of unsigned(8 downto 0);
    signal ct_ra  : t_u9x2 := (others => (others => '0'));
    signal ct_wa  : unsigned(8 downto 0) := (others => '0');
    signal ct_we  : std_logic := '0';
    signal ct_wd  : std_logic_vector(23 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [C] per-line / per-pixel accumulators: q (slat coordinate), rl (distance along the slat), tx (twist)
    signal l_first : std_logic := '1';
    signal aq  : unsigned(21 downto 0) := (others => '0');
    signal ar  : signed(20 downto 0) := (others => '0');
    signal at  : signed(27 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [D] pixel path
    signal p1_q   : unsigned(21 downto 0) := (others => '0');
    signal p1_r   : unsigned(11 downto 0) := (others => '0');
    signal p1_t, p1_c : unsigned(15 downto 0) := (others => '0');
    signal p2_v   : unsigned(12 downto 0) := (others => '0');
    signal p2_e   : unsigned(15 downto 0) := (others => '0');
    signal p2_li  : unsigned(5 downto 0) := (others => '0');
    signal p3_lcb : unsigned(6 downto 0) := (others => '0');
    signal p4_vt  : std_logic_vector(31 downto 0) := (others => '0');

    type t_u13a is array (natural range <>) of unsigned(12 downto 0);
    signal vd  : t_u13a(3 to 9) := (others => (others => '0'));
    type t_u16a is array (natural range <>) of unsigned(15 downto 0);
    signal ed  : t_u16a(3 to 4) := (others => (others => '0'));
    type t_u7a is array (natural range <>) of unsigned(6 downto 0);
    signal lcbd : t_u7a(4 to 9) := (others => (others => '0'));

    type t_u16x2 is array (0 to 1) of unsigned(15 downto 0);
    type t_u8x2 is array (0 to 1) of unsigned(7 downto 0);
    type t_u5x2 is array (0 to 1) of unsigned(4 downto 0);
    type t_u4x2 is array (0 to 1) of unsigned(3 downto 0);
    type t_u7x2 is array (0 to 1) of unsigned(6 downto 0);
    type t_u10x2 is array (0 to 1) of unsigned(9 downto 0);
    type t_u11x2 is array (0 to 1) of unsigned(10 downto 0);
    type t_u14x2 is array (0 to 1) of unsigned(13 downto 0);
    type t_s16x2 is array (0 to 1) of signed(15 downto 0);
    type t_s9x2 is array (0 to 1) of signed(8 downto 0);
    type t_s10x2 is array (0 to 1) of signed(9 downto 0);
    type t_u8a is array (natural range <>) of unsigned(7 downto 0);
    type t_slv32x2 is array (0 to 1) of std_logic_vector(31 downto 0);
    signal p5_al  : t_u16x2 := (others => (others => '0'));
    signal sl_a   : t_u8x2 := (others => (others => '0'));
    signal sl_q, p8_w : t_slv32x2 := (others => (others => '0'));
    signal p6_dl, p7_dl, p8_dl : t_u4x2 := (others => (others => '0'));
    signal p6_sd, p7_sd, p8_sd, p9_sd : std_logic_vector(0 to 1) := (others => '0');
    signal p10_st, p11_st, p12_st, p13_st : std_logic_vector(0 to 1) := (others => '0');
    signal p6_ix, p7_ix : t_u5x2 := (others => (others => '0'));
    signal p8_dlc : t_u5x2 := (others => (others => '0'));
    signal p9_bf  : t_u14x2 := (others => (others => '0'));
    signal p9_lc  : t_u10x2 := (others => (others => '0'));
    signal p9_h   : t_u7x2 := (others => (others => '0'));
    signal p10_x, p11_x, p11_g, p12_x : t_s16x2 := (others => (others => '0'));
    signal p10_hx : t_u11x2 := (others => (others => '0'));
    signal p11_hd, p12_hd, p13_hd : t_u8x2 := (others => (others => '0'));
    signal p10_lci, p11_lci, p12_lci : t_u9x2 := (others => (others => '0'));
    signal p13_sd : t_s9x2 := (others => (others => '0'));
    signal p14_sf : t_s10x2 := (others => (others => '0'));
    signal p14_ca, p14_k, p15_ca, p15_cf : t_u4x2 := (others => (others => '0'));
    signal p15_k  : unsigned(3 downto 0) := (others => '0');
    signal p15_d, p16_d : t_slv24x2 := (others => (others => '0'));
    signal p16_w  : t_u4x2 := (others => (others => '0'));
    signal p16_ce : unsigned(4 downto 0) := (others => '0');
    signal p16_k  : unsigned(3 downto 0) := (others => '0');
    type t_u12x6 is array (0 to 5) of unsigned(11 downto 0);
    signal p17_lo : t_u12x6 := (others => (others => '0'));
    signal p17_grey : unsigned(9 downto 0) := (others => '0');
    signal p17_lk, p18_lk, p19_lk : unsigned(11 downto 0) := (others => '0');
    type t_u14x3 is array (0 to 2) of unsigned(13 downto 0);
    signal p18_sa, p18_sb : t_u14x3 := (others => (others => '0'));
    signal p18_grey : unsigned(9 downto 0) := (others => '0');
    signal p19_b  : t_u14x3 := (others => (others => '0'));
    type t_u15x3 is array (0 to 2) of unsigned(14 downto 0);
    signal p20_sm : t_u15x3 := (others => (others => '0'));
    type t_u9x3 is array (0 to 2) of unsigned(8 downto 0);
    signal ex_a   : t_u9x3 := (others => (others => '0'));
    type t_slv10x3 is array (0 to 2) of std_logic_vector(9 downto 0);
    signal ex_q, ex_r : t_slv10x3 := (others => (others => '0'));
    type t_u10x3 is array (0 to 2) of unsigned(9 downto 0);
    signal p24_c  : t_u10x3 := (others => (others => '0'));
    signal p25_y1, p25_y2, p25_y3, p25_u1, p25_u2, p25_u3, p25_v1, p25_v2, p25_v3 : signed(19 downto 0)
        := (others => '0');
    signal p26_y, p26_u, p26_v : unsigned(9 downto 0) := (others => '0');
    signal s_y11, s_u11, s_v11 : unsigned(9 downto 0) := (others => '0');
    signal s_d1, s_d2 : t_u10x3 := (others => (others => '0'));
    signal s_y13, s_u13, s_v13, s_y14, s_u14, s_v14 : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [S] camera
    signal cm_avq, cm_first : std_logic := '0';
    signal cm_col : unsigned(10 downto 0) := (others => '0');
    signal cm_l   : unsigned(7 downto 0) := (others => '0');
    signal cm_o, cm_ol, cm_of : unsigned(15 downto 0) := (others => '0');
    signal cm_h1, cm_h2 : unsigned(15 downto 0) := (others => '0');
    signal cm_cnt : unsigned(19 downto 0) := (others => '0');
    signal cm_lum : std_logic := '0';
    type t_cs is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cms : t_cs := (others => (others => '0'));
    attribute no_rw_check of cms : signal is true;
    signal cms_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal cms_ra, cms_wa : unsigned(7 downto 0) := (others => '0');
    signal cms_we : std_logic := '0';
    signal cms_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal cm_old : unsigned(15 downto 0) := (others => '0');
    signal cm_ce  : std_logic_vector(0 to 4) := (others => '0');
    signal cm_md  : unsigned(7 downto 0) := (others => '0');
    signal cm_o2, cm_h1s : unsigned(15 downto 0) := (others => '0');
    signal cm_dd  : signed(16 downto 0) := (others => '0');
    signal cm_nv  : unsigned(7 downto 0) := (others => '0');
    signal cm_mr  : unsigned(6 downto 0) := (others => '0');
    signal cm_acc, cm_c : unsigned(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- clip(sd + 4, 0, 8)
    function f_cov(v : signed) return unsigned is
        variable t : signed(10 downto 0);
    begin
        t := resize(v, 11) + 4;
        if t(10) = '1' then return to_unsigned(0, 4);
        elsif t >= 8 then return to_unsigned(8, 4);
        else return unsigned(t(3 downto 0)); end if;
    end function;
    -- D x {0, 1, 2, 3}
    function f_d3(d : unsigned(7 downto 0); c : unsigned(1 downto 0)) return unsigned is
    begin
        case c is
            when "00" => return to_unsigned(0, 12);
            when "01" => return resize(d, 12);
            when "10" => return shift_left(resize(d, 12), 1);
            when others => return resize(d, 12) + shift_left(resize(d, 12), 1);
        end case;
    end function;
begin
    ---------------------------------------------------------------------------
    -- memories
    p_vt : process(clk) begin
        if rising_edge(clk) then
            vt_q <= vt(to_integer(vt_ra));
            if vt_we = '1' then vt(to_integer(vt_wa)) <= vt_wd; end if;
        end if;
    end process;
    p_ct0 : process(clk) begin
        if rising_edge(clk) then
            ct_q(0) <= ct0(to_integer(ct_ra(0)));
            if ct_we = '1' then ct0(to_integer(ct_wa)) <= ct_wd; end if;
        end if;
    end process;
    p_ct1 : process(clk) begin
        if rising_edge(clk) then
            ct_q(1) <= ct1(to_integer(ct_ra(1)));
            if ct_we = '1' then ct1(to_integer(ct_wa)) <= ct_wd; end if;
        end if;
    end process;
    p_sl0 : process(clk) begin
        if rising_edge(clk) then sl_q(0) <= C_DC_SLAB(to_integer(sl_a(0))); end if;
    end process;
    p_sl1 : process(clk) begin
        if rising_edge(clk) then sl_q(1) <= C_DC_SLAB(to_integer(sl_a(1))); end if;
    end process;
    p_ex0 : process(clk) begin
        if rising_edge(clk) then ex_q(0) <= C_DC_EXP(to_integer(ex_a(0))); end if;
    end process;
    p_ex1 : process(clk) begin
        if rising_edge(clk) then ex_q(1) <= C_DC_EXP(to_integer(ex_a(1))); end if;
    end process;
    p_ex2 : process(clk) begin
        if rising_edge(clk) then ex_q(2) <= C_DC_EXP(to_integer(ex_a(2))); end if;
    end process;
    p_seqrom : process(clk) begin
        if rising_edge(clk) then sq_q <= C_DC_SEQ(to_integer(sq_a)); end if;
    end process;
    p_knot : process(clk) begin
        if rising_edge(clk) then kn_q <= C_DC_KNOT(to_integer(kn_a)); end if;
    end process;
    p_cms : process(clk) begin
        if rising_edge(clk) then
            cms_q <= cms(to_integer(cms_ra));
            if cms_we = '1' then cms(to_integer(cms_wa)) <= cms_wd; end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- [A] timing ID, the vblank zone (no avid for 1024 clocks), the width, the
    -- coating zone, the sync delays
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= to_integer(unsigned(registers_in(8)(3 downto 0)));
            for i in 0 to 7 loop r_kin(i) <= registers_in(i); end loop;
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;

            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
            end if;

            -- K4: the label index at load (0 .. 3), else four zones latched 8 counts inside (the ends at once)
            v_k := unsigned(r_kin(3));
            if v_k < 4 then
                s_z4 <= v_k(1 downto 0);
            elsif v_k(7 downto 3) /= "00000" and v_k(7 downto 3) /= "11111" then
                s_z4 <= v_k(9 downto 8);
            elsif v_k(9 downto 3) = "0000000" then
                s_z4 <= "00";
            elsif v_k(9 downto 3) = "1111111" then
                s_z4 <= "11";
            end if;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
            end loop;
            av(1 to C_AV) <= av(0 to C_AV - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;
    ---------------------------------------------------------------------------
    -- [A] Generated avid (bouquet's: parity-locked, 6 or 7 clocks after the
    -- source's first avid sample, field-latched width)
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
            g_rsr <= g_rsr(3 downto 0) & '0';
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
                g_cnt  <= to_unsigned(1, 12);
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_w or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(3) = '1') or (g_sel = '1' and g_rsr(4) = '1') else '0';
    ---------------------------------------------------------------------------
    -- [B] SEQUENCER: started at every vblank zone (a field start), one serial
    -- multiplier (20 x 16, a bit a clock), the SEQ ROM (3 clocks), the slat
    -- loop, the coating table.  Every state moves on; the next zone restarts it.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        constant SQ_IDLE : integer := 0;
        constant S_MW   : integer := 1;
        constant S_L0   : integer := 2;
        constant S_R1   : integer := 8;
        constant S_R2   : integer := 9;
        constant S_V0   : integer := 50;
        constant S_C0   : integer := 60;
        variable v_p    : unsigned(36 downto 0);
        variable v_u    : unsigned(9 downto 0);
        variable v_c    : unsigned(9 downto 0);
        variable v_ix   : unsigned(7 downto 0);
        variable v_al   : signed(17 downto 0);
        variable v_tt   : signed(17 downto 0);
        variable v_w    : std_logic_vector(15 downto 0);
        variable v_nx   : signed(7 downto 0);
        variable v_gl   : signed(13 downto 0);
        variable v_q    : unsigned(21 downto 0);
        variable v_x1, v_x2 : unsigned(15 downto 0);
        variable v_hd   : signed(10 downto 0);
        variable v_s32  : signed(31 downto 0);
        variable v_pm   : unsigned(36 downto 0);
        variable v_ma   : unsigned(19 downto 0);
        variable v_mb   : unsigned(15 downto 0);
        variable v_um   : unsigned(9 downto 0);

        -- a multiply by operand code: the operands are fetched the next clock from m_sel (timing: a small
        -- registered select beside the operand mux instead of the whole state decode)
        procedure mulc(c : integer; ret : integer) is
        begin
            m_sel <= to_unsigned(c, 5); m_go <= '1';
            sq_mwr <= ret; sq_st <= S_MW;
        end procedure;
        procedure lerp(base : integer; x : unsigned(9 downto 0); dec : std_logic; ret : integer) is
        begin
            lp_base <= to_unsigned(base, 9); lp_x <= x; lp_dec <= dec; sq_lr <= ret; sq_st <= S_L0;
        end procedure;
        procedure rom(a : unsigned(8 downto 0); ret : integer) is
        begin
            sq_a <= a; sq_rr <= ret; sq_st <= S_R1;
        end procedure;
    begin
        if rising_edge(clk) then
            sq_r <= sq_q;
            kn_r <= kn_q;
            vt_we <= '0';
            ct_we <= '0';
            -- the multiplier: {hi, lo} = a x lo, a bit a clock
            m_go <= '0';
            m_done <= '0';
            if m_go = '1' then
                v_pm := m_hi(20 downto 0) & m_lo;
                if k_h5 >= 512 then v_um := k_h5 - 512; else v_um := 512 - k_h5; end if;
                if v_um > 20 then v_um := v_um - 20; else v_um := (others => '0'); end if;
                case to_integer(m_sel) is
                    when 0 => v_ma := resize(lp_d, 20); v_mb := resize(lp_x(4 downto 0), 16);
                    when 1 => v_ma := to_unsigned(218, 20); v_mb := resize(k_h6, 16);
                    when 2 => v_ma := resize(v_pm(17 downto 10), 20); v_mb := resize(r_pres, 16);
                    when 3 => v_ma := to_unsigned(95, 20); v_mb := resize(v_pm(15 downto 8), 16);
                    when 4 => v_ma := resize(lp_r, 20); v_mb := to_unsigned(27307, 16);
                    when 5 => v_ma := resize(q_x, 20); v_mb := resize(q_om, 16);
                    when 6 => v_ma := resize(lp_r, 20); v_mb := to_unsigned(9421, 16);
                    when 7 => v_ma := resize(q_x, 20); v_mb := unsigned(sq_r);
                    when 8 => v_ma := to_unsigned(2129, 20); v_mb := resize(v_um, 16);
                    when 9 => v_ma := to_unsigned(C_DC_T_KT(s_tid), 20); v_mb := lp_r;
                    when 10 => v_ma := resize(lp_r, 20); v_mb := resize(q_om, 16);
                    when 11 =>
                        if r_cols = '1' then v_ma := to_unsigned(C_DC_T_KY(s_tid), 20);
                        else v_ma := to_unsigned(C_DC_T_KX(s_tid), 20); end if;
                        v_mb := resize(v_pm(22 downto 8), 16);
                    when 12 =>
                        v_ma := resize(v_pm(32 downto 16), 20);
                        if r_cols = '1' then v_mb := to_unsigned(C_DC_T_HM1(s_tid), 16);
                        else v_mb := to_unsigned(C_DC_T_WM1(s_tid), 16); end if;
                    when 13 => v_ma := resize(lp_r, 20); v_mb := to_unsigned(C_DC_T_IVPP(s_tid), 16);
                    when 14 => v_ma := to_unsigned(C_DC_T_KP(s_tid), 20); v_mb := q_rn;
                    when 15 =>
                        v_ma := resize(q_n, 20);
                        if r_cols = '1' then v_mb := to_unsigned(C_DC_T_KQX(s_tid), 16);
                        else v_mb := to_unsigned(C_DC_T_KQ(s_tid), 16); end if;
                    when 16 => v_ma := resize(v_pm(19 downto 4), 20); v_mb := to_unsigned(C_DC_T_WM1(s_tid), 16);
                    when 17 => v_ma := resize(q_rn, 20); v_mb := to_unsigned(4023, 16);
                    when 18 => v_ma := resize(q_step, 20); v_mb := resize(resize(q_n, 7) + 7, 16);
                    when 19 => v_ma := resize(q_gstep, 20); v_mb := resize(resize(q_n, 7) + 7, 16);
                    when others => v_ma := resize(q_ap, 20); v_mb := unsigned(sq_r);
                end case;
                m_a <= v_ma; m_lo <= v_mb;
                m_hi <= (others => '0'); m_cnt <= (others => '0'); m_run <= '1';
            elsif m_run = '1' then
                if m_lo(0) = '1' then
                    v_p(21 downto 0) := resize(m_hi, 22) + resize(m_a, 22);
                else
                    v_p(21 downto 0) := resize(m_hi, 22);
                end if;
                m_hi <= v_p(21 downto 1);
                m_lo <= v_p(0) & m_lo(15 downto 1);
                m_cnt <= m_cnt + 1;
                if m_cnt = 15 then m_run <= '0'; m_done <= '1'; end if;
            end if;
            v_p := m_hi(20 downto 0) & m_lo;

            if s_zgo = '1' then
                -- the field start: glides (S7 On: 1/8 a field), +-1 holds, switches, presence
                if r_kin(6)(0) = '1' then
                    v_gl := signed(shift_left(resize(unsigned(r_kin(0)), 14), 3)) - signed(resize(k_g1, 14));
                    v_gl := signed(resize(k_g1, 14)) + shift_right(v_gl, 3); k_g1 <= unsigned(v_gl(12 downto 0));
                    v_gl := signed(shift_left(resize(unsigned(r_kin(2)), 14), 3)) - signed(resize(k_g3, 14));
                    v_gl := signed(resize(k_g3, 14)) + shift_right(v_gl, 3); k_g3 <= unsigned(v_gl(12 downto 0));
                    v_gl := signed(shift_left(resize(unsigned(r_kin(7)), 14), 3)) - signed(resize(k_g12, 14));
                    v_gl := signed(resize(k_g12, 14)) + shift_right(v_gl, 3); k_g12 <= unsigned(v_gl(12 downto 0));
                else
                    k_g1 <= unsigned(r_kin(0)) & "000";
                    k_g3 <= unsigned(r_kin(2)) & "000";
                    k_g12 <= unsigned(r_kin(7)) & "000";
                end if;
                v_hd := signed(resize(unsigned(r_kin(1)), 11)) - signed(resize(k_h2, 11));
                if v_hd(10 downto 1) /= 0 and v_hd /= -1 then
                    k_h2 <= unsigned(r_kin(1));
                end if;
                v_hd := signed(resize(unsigned(r_kin(4)), 11)) - signed(resize(k_h5, 11));
                if v_hd(10 downto 1) /= 0 and v_hd /= -1 then
                    k_h5 <= unsigned(r_kin(4));
                end if;
                v_hd := signed(resize(unsigned(r_kin(5)), 11)) - signed(resize(k_h6, 11));
                if v_hd(10 downto 1) /= 0 and v_hd /= -1 then
                    k_h6 <= unsigned(r_kin(5));
                end if;
                r_cols  <= r_kin(6)(1);
                r_light <= r_kin(6)(2);
                r_lead  <= r_kin(6)(3);
                r_src   <= r_kin(6)(4);
                r_z4    <= s_z4;
                if r_kin(6)(4) = '1' or cm_lum = '1' then
                    r_pres <= r_pres + shift_right(to_unsigned(255, 8) - r_pres, 3);
                else
                    r_pres <= r_pres - resize(shift_right(resize(r_pres, 9) + 7, 3), 8);
                end if;
                sq_st <= 10;
            else
                case sq_st is
                    when SQ_IDLE => null;
                    when S_MW =>
                        if m_done = '1' then sq_st <= sq_mwr; end if;
                    -- lerp33: t[i] + ((t[i+1] - t[i]) f) >> 5 (dec: t[i] - ((t[i] - t[i+1]) f + 31) >> 5)
                    when 2 => sq_a <= lp_base + resize(lp_x(9 downto 5), 9); sq_st <= 3;
                    when 3 => sq_a <= lp_base + resize(lp_x(9 downto 5), 9) + 1; sq_st <= 4;
                    when 4 => sq_st <= 5;
                    when 5 => lp_a <= unsigned(sq_r); sq_st <= 6;
                    when 6 =>
                        -- one subtractor, operands swapped for dec
                        if lp_dec = '1' then v_x1 := lp_a; v_x2 := unsigned(sq_r);
                        else v_x1 := unsigned(sq_r); v_x2 := lp_a; end if;
                        lp_d <= v_x1 - v_x2; sq_st <= 38;
                    when 38 => mulc(0, 7);
                    when 7 =>
                        if lp_dec = '1' then lp_r <= lp_a - resize(shift_right(v_p(20 downto 0) + 31, 5), 16);
                        else lp_r <= lp_a + resize(v_p(20 downto 5), 16); end if;
                        sq_st <= sq_lr;
                    when S_R1 => sq_st <= S_R2;
                    when S_R2 => sq_st <= sq_rr;

                    -- mix = ((K6 x 218) >> 10) x pres >> 8: how far the camera takes over; its gain
                    when 10 => mulc(1, 11);
                    when 11 => mulc(2, 12);
                    when 12 =>
                        q_om <= to_unsigned(256, 9) - resize(v_p(15 downto 8), 9);
                        mulc(3, 13);
                    when 13 => r_gc <= v_p(14 downto 8); lerp(C_DC_SEQ_C13, k_g1(12 downto 3), '0', 14);
                    -- Angle: A = 4005 + 27307 c >> 15, the wave's share (1 - mix)
                    when 14 => mulc(4, 15);
                    when 15 => q_x <= to_unsigned(4005, 16) + resize(v_p(30 downto 15), 16); sq_st <= 16;
                    when 16 => mulc(5, 17);
                    when 17 => q_ap <= v_p(22 downto 8); lerp(C_DC_SEQ_C15, k_h2, '0', 18);
                    -- Waves; the slat count; 65536 / n; the wave step
                    when 18 => mulc(6, 19);
                    when 19 =>
                        q_x <= to_unsigned(819, 16) + resize(v_p(29 downto 15), 16);
                        rom(to_unsigned(C_DC_SEQ_N, 9) + resize(k_g3(12 downto 7), 9), 20);
                    when 20 =>
                        q_n <= unsigned(sq_r(13 downto 8));
                        rom(to_unsigned(C_DC_SEQ_RN, 9) + resize(unsigned(sq_r(13 downto 9)), 9), 21);
                    when 21 => q_rn <= unsigned(sq_r); mulc(7, 22);
                    when 22 =>
                        q_step <= v_p(27 downto 12);
                        -- Wave: |K5 - 512| past a 20 deadband, x 2129 >> 10, clamped
                        -- |K5 - 512| - 20 at the operand fetch
                        mulc(8, 23);
                    when 23 =>
                        if v_p(20 downto 10) > 1023 then v_c := (others => '1'); else v_c := v_p(19 downto 10); end if;
                        lerp(C_DC_SEQ_C16, v_c, '0', 24);
                    when 24 => mulc(9, 25);
                    when 25 =>
                        if k_h5 < 512 then r_P <= r_P - resize(v_p(35 downto 16), 24);
                        else r_P <= r_P + resize(v_p(35 downto 16), 24); end if;
                        lerp(C_DC_SEQ_C16, k_g12(12 downto 3), '0', 26);
                    -- Twist: tq = cP (1 - mix); its step per px (Rows) or per line (Columns), centred
                    when 26 => mulc(10, 27);
                    when 27 =>
                        mulc(11, 28);
                    when 28 =>
                        r_txs <= v_p(32 downto 16);
                        mulc(12, 29);
                    when 29 =>
                        r_tx0 <= -signed(resize(v_p(27 downto 1), 28));
                        lerp(C_DC_SEQ_SMX, k_g12(12 downto 3), '1', 30);
                    -- edge steepness: its clamp (by Twist), the slats' own (by the pitch)
                    when 30 => mulc(13, 31);
                    when 31 =>
                        if v_p(26 downto 8) > 2047 then r_smax <= (others => '1'); else r_smax <= v_p(18 downto 8); end if;
                        mulc(14, 32);
                    when 32 =>
                        if v_p(35 downto 24) > 2047 then r_pp <= (others => '1'); else r_pp <= v_p(34 downto 24); end if;
                        mulc(15, 33);
                    -- the slat coordinate's step and start (Columns: centred on the middle column)
                    when 33 =>
                        if r_cols = '1' then
                            r_qstep <= v_p(19 downto 4);
                            mulc(16, 34);
                        else
                            r_qstep <= v_p(15 downto 0);
                            r_q0 <= to_unsigned(32768, 22) + resize(v_p(15 downto 1), 22);
                            mulc(17, 35);
                        end if;
                    when 34 =>
                        v_q := to_unsigned(32768, 22) + shift_left(resize(q_n, 22), 15);
                        r_q0 <= v_q - resize(v_p(27 downto 1), 22);
                        mulc(17, 35);
                    -- the slat loop's start (slat -4): phase (2m + 1) step - P, the slant g = (2m + 1) gstep
                    when 35 => q_gstep <= v_p(31 downto 16); mulc(18, 36);
                    when 36 =>
                        vl_ph <= v_p(15 downto 0) - r_P(23 downto 8);
                        mulc(19, 37);
                    when 37 =>
                        vl_g <= v_p(15 downto 0);
                        vl_kk <= -signed(resize(q_n(5 downto 1), 8)) - 4;
                        vl_j <= (others => '0'); vl_prev <= (others => '0');
                        sq_st <= S_V0;
                    -- per slat: the quarter sine
                    when S_V0 =>
                        vl_neg <= vl_ph(15);
                        if vl_ph(14) = '1' then v_ix := not vl_ph(13 downto 6); else v_ix := vl_ph(13 downto 6); end if;
                        rom(to_unsigned(C_DC_SEQ_SIN, 9) + resize(v_ix, 9), 51);
                    when 51 => mulc(20, 52);
                    when 52 =>
                        -- (Ap w) >> 15, w < 0 rounds down: -((Ap |w| + 32767) >> 15)
                        -- (timing) registered first; the rounding below as a floor shift of the negation
                        vl_pp <= v_p(30 downto 0);
                        sq_st <= 55;
                    when 55 =>
                        -- -((x + 32767) >> 15) = (-x) >> 15 (floor)
                        if vl_neg = '1' then v_s32 := -signed('0' & vl_pp);
                        else v_s32 := signed('0' & vl_pp); end if;
                        vl_tt <= resize(shift_right(v_s32, 15), 18);
                        sq_st <= 54;
                    when 54 =>
                        vl_al <= vl_tt - signed(resize(vl_g, 18));
                        sq_st <= 53;
                    when 53 =>
                        if vl_kk(7) = '1' then v_al := -vl_al; else v_al := vl_al; end if;
                        v_w := vl_kk(7) & "00" & std_logic_vector(unsigned(v_al(15 downto 3)));
                        vt_we <= '1'; vt_wa <= vl_j; vt_wd <= v_w & vl_prev;
                        vl_prev <= v_w;
                        -- the next slat: m falls to the centre row, holds once, then rises
                        v_nx := vl_kk + 1;
                        vl_kk <= v_nx;
                        if v_nx(7) = '1' then
                            vl_ph <= vl_ph - shift_left(q_step, 1);
                            vl_g <= vl_g - shift_left(q_gstep, 1);
                        elsif v_nx /= 0 then
                            vl_ph <= vl_ph + shift_left(q_step, 1);
                            vl_g <= vl_g + shift_left(q_gstep, 1);
                        end if;
                        vl_j <= vl_j + 1;
                        if vl_j = resize(q_n, 6) + 7 then
                            cb_a <= (others => '0'); sq_st <= S_C0;
                        else
                            sq_st <= S_V0;
                        end if;
                    -- the coating table: 64 knots, 8 entries between (both copies)
                    when S_C0 => kn_a <= r_z4 & r_light & cb_a; sq_st <= 61;
                    when 61 =>
                        if cb_a = 63 then kn_a <= r_z4 & r_light & cb_a;
                        else kn_a <= r_z4 & r_light & (cb_a + 1); end if;
                        sq_st <= 62;
                    when 62 => sq_st <= 63;
                    when 63 => cb_k0 <= kn_r; sq_st <= 64;
                    when 64 =>
                        for ch in 0 to 2 loop
                            cb_acc(ch) <= shift_left(resize(unsigned(cb_k0(23 - 8 * ch downto 16 - 8 * ch)), 11), 3);
                            cb_d(ch) <= signed(resize(unsigned(kn_r(23 - 8 * ch downto 16 - 8 * ch)), 9))
                                        - signed(resize(unsigned(cb_k0(23 - 8 * ch downto 16 - 8 * ch)), 9));
                        end loop;
                        cb_f <= (others => '0');
                        sq_st <= 65;
                    when 65 =>
                        ct_we <= '1'; ct_wa <= cb_a & cb_f;
                        for ch in 0 to 2 loop
                            ct_wd(23 - 8 * ch downto 16 - 8 * ch) <= std_logic_vector(cb_acc(ch)(10 downto 3));
                            cb_acc(ch) <= unsigned(signed(cb_acc(ch)) + resize(cb_d(ch), 11));
                        end loop;
                        cb_f <= cb_f + 1;
                        if cb_f = 7 then
                            if cb_a = 63 then sq_st <= SQ_IDLE;
                            else cb_a <= cb_a + 1; sq_st <= S_C0; end if;
                        end if;
                    when others => sq_st <= SQ_IDLE;
                end case;
            end if;
        end if;
    end process p_seq;

    -- the window's exponent from S = min(pitch steepness, the Twist clamp): highest set bit in 2 .. 10 (2 below),
    -- the next bit as m (1 + m/2); 2^10 and up as 2^9 x 1.5
    p_em : process(clk)
        variable v_s : unsigned(10 downto 0);
        variable v_e : integer range 2 to 10;
        variable v_m : std_logic;
    begin
        if rising_edge(clk) then
            -- (timing) the min registered first
            if r_pp > r_smax then r_sv <= r_smax; else r_sv <= r_pp; end if;
            v_s := r_sv;
            v_e := 2;
            for b in 2 to 10 loop if v_s(b) = '1' then v_e := b; end if; end loop;
            v_m := v_s(v_e - 1);
            if v_e = 10 then v_m := '1'; v_e := 9; end if;
            if v_s(10 downto 2) = 0 then v_m := '0'; end if;
            r_e <= to_unsigned(v_e - 2, 3); r_m <= v_m;
            -- (timing) one copy per consumer, chained so they cannot merge (quasi-static: the delay is free)
            r_ec(0) <= r_e; r_mc(0) <= r_m;
            for i in 1 to 3 loop r_ec(i) <= r_ec(i - 1); r_mc(i) <= r_mc(i - 1); end loop;
        end if;
    end process p_em;

    ---------------------------------------------------------------------------
    -- [C] the slat coordinate q, the distance along the slat rl, the twist tx,
    -- one accumulator each: Rows step q per line (at the generated avid's start)
    -- and rl / tx per pixel (pixel p at p + 4, reloaded before the line);
    -- Columns the other way round.
    ---------------------------------------------------------------------------
    p_acc : process(clk)
    begin
        if rising_edge(clk) then
            if s_zgo = '1' then l_first <= '1'; end if;
            if g_start = '1' then l_first <= '0'; end if;
            if r_cols = '0' then
                -- Rows: q per line; rl, tx per pixel (reloaded before each line)
                if g_start = '1' then
                    if l_first = '1' then aq <= r_q0; else aq <= aq + resize(r_qstep, 22); end if;
                end if;
                if av(C_D0) = '1' then
                    ar <= ar + to_signed(C_DC_T_RXS(s_tid), 21);
                    at <= at + signed(resize(r_txs, 28));
                else
                    ar <= to_signed(C_DC_T_RL0(s_tid), 21);
                    at <= r_tx0;
                end if;
            else
                -- Columns: q per pixel (reloaded before each line); rl, tx per line
                if av(C_D0) = '1' then aq <= aq + resize(r_qstep, 22); else aq <= r_q0; end if;
                if g_start = '1' then
                    if l_first = '1' then
                        ar <= to_signed(C_DC_T_RLY0(s_tid), 21); at <= r_tx0;
                    else
                        ar <= ar + to_signed(C_DC_T_RLYS(s_tid), 21); at <= at + signed(resize(r_txs, 28));
                    end if;
                end if;
            end if;
        end if;
    end process p_acc;

    ---------------------------------------------------------------------------
    -- [S] CAMERA: luma (or Osc) one-pole across, 8-px cells with a vertical
    -- slew in the store, x the gain per cell (serial), one-pole across.  The
    -- presence flag: lit source pixels this field > 1/32 of the frame.
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_e, v_f : signed(17 downto 0);
        variable v_l : unsigned(7 downto 0);
        variable v_n : signed(16 downto 0);
        variable v_a : unsigned(16 downto 0);
        variable v_c : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            cm_avq <= data_in.avid;
            -- the Osc: a slow diagonal triangle wave
            if s_zgo = '1' then
                cm_of <= cm_of + to_unsigned(C_DC_T_OT(s_tid), 16);
                cm_ol <= cm_of;
                cm_first <= '1';
            elsif cm_avq = '1' and data_in.avid = '0' then
                cm_ol <= cm_ol + to_unsigned(C_DC_T_OY(s_tid), 16);
                cm_first <= '0';
            end if;
            if data_in.avid = '1' and cm_avq = '0' then
                cm_o <= cm_ol;
            else
                cm_o <= cm_o + to_unsigned(C_DC_T_OX(s_tid), 16);
            end if;
            if r_src = '1' then
                if cm_o(15) = '1' then cm_l <= not cm_o(14 downto 7); else cm_l <= cm_o(14 downto 7); end if;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then cm_l <= v_l - 16; else cm_l <= (others => '0'); end if;
            end if;
            -- presence
            if s_zgo = '1' then
                if cm_cnt > to_unsigned(C_DC_T_PTHR(s_tid), 20) then cm_lum <= '1'; else cm_lum <= '0'; end if;
                cm_cnt <= (others => '0');
            elsif data_in.avid = '1' and unsigned(data_in.y(9 downto 2)) >= 24 and cm_cnt(19) = '0' then
                cm_cnt <= cm_cnt + 1;
            end if;
            -- one-pole across (1/16), reset at the line start
            if cm_avq = '1' then cm_col <= cm_col + 1; else cm_col <= (others => '0'); end if;
            if cm_avq = '1' and cm_col = 0 then
                cm_h1 <= cm_l & x"00";
            else
                v_e := signed(resize(cm_l & x"00", 18)) - signed(resize(cm_h1, 18));
                v_f := signed(resize(cm_h1, 18)) + shift_right(v_e, 4);
                cm_h1 <= unsigned(v_f(15 downto 0));
            end if;
            -- cells: read, slew (1/8, SD 1/4; the field's first row loads), write; the gain on 7 bits
            cm_ce(0) <= '0';
            if cm_col(2 downto 0) = "111" then cm_ce(0) <= '1'; cms_ra <= cm_col(10 downto 3); end if;
            cm_ce(1 to 4) <= cm_ce(0 to 3);
            cm_old <= unsigned(cms_q);
            -- (timing) the slew in three steps: difference, update + write, clamp
            if cm_ce(2) = '1' then
                cm_o2 <= cm_old; cm_h1s <= cm_h1;
                cm_dd <= signed('0' & cm_h1) - signed('0' & cm_old);
            end if;
            cms_we <= '0';
            if cm_ce(3) = '1' then
                if cm_first = '1' then
                    v_n := signed('0' & cm_h1s);
                elsif C_DC_T_SD(s_tid) = 1 then
                    v_n := signed('0' & cm_o2) + shift_right(cm_dd, 2);
                else
                    v_n := signed('0' & cm_o2) + shift_right(cm_dd, 3);
                end if;
                cms_wd <= std_logic_vector(v_n(15 downto 0)); cms_wa <= cms_ra; cms_we <= '1';
                cm_nv <= unsigned(v_n(15 downto 8));
            end if;
            if cm_ce(4) = '1' then
                -- clamp((v >> 8) - 26, 0, 153)
                v_c := cm_nv;
                if v_c < 26 then cm_md <= (others => '0');
                elsif v_c > 179 then cm_md <= to_unsigned(153, 8);
                else cm_md <= v_c - 26; end if;
                cm_mr <= r_gc; cm_acc <= (others => '0');
                cm_c <= cm_acc;
            else
                if cm_mr(0) = '1' then v_a := resize(cm_acc, 17) + shift_left(resize(cm_md, 17), 7);
                else v_a := resize(cm_acc, 17); end if;
                cm_acc <= v_a(16 downto 1); cm_mr <= '0' & cm_mr(6 downto 1);
            end if;
            v_e := signed(resize(cm_c, 18)) - signed(resize(cm_h2, 18));
            v_f := signed(resize(cm_h2, 18)) + shift_right(v_e, 3);
            cm_h2 <= unsigned(v_f(15 downto 0));
        end if;
    end process p_cam;
    ---------------------------------------------------------------------------
    -- [D] PIXEL PATH (stage k = pixel p at p + 4 + k clocks after the
    -- generated avid's start)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_a : unsigned(15 downto 0);
        variable v_x : signed(15 downto 0);
        variable v_u : unsigned(12 downto 0);
        variable v_l : unsigned(10 downto 0);
        variable v_t : signed(15 downto 0);
        variable v_k : unsigned(3 downto 0);
        variable v_ca, v_cf, v_ce : unsigned(3 downto 0);
        variable v_db : unsigned(8 downto 0);
        variable v_ix : unsigned(10 downto 0);
        variable v_r, v_gg, v_bb : signed(19 downto 0);
        variable v_y, v_uu, v_vv : signed(19 downto 0);
        variable v_ce5 : unsigned(4 downto 0);
        variable v_rla : unsigned(20 downto 0);
        variable v_txa : unsigned(27 downto 0);
        variable v_h : unsigned(10 downto 0);
        variable v_sb : unsigned(13 downto 0);
        variable v_sm : signed(15 downto 0);
        variable v_e16 : unsigned(15 downto 0);
        variable v_w : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: q, |rl| >> 8, |tx| >> 8, the camera
            p1_q <= aq;
            v_rla := unsigned(abs(ar)); p1_r <= v_rla(19 downto 8);
            v_txa := unsigned(abs(at)); p1_t <= v_txa(23 downto 8);
            p1_c <= cm_h2;
            -- 2: table address, v, E, the slant index
            vt_ra <= p1_q(21 downto 16) + 4;
            p2_v <= p1_q(15 downto 3);
            p2_e <= p1_t + p1_c;
            if p1_r(11) = '1' then p2_li <= (others => '1'); else p2_li <= p1_r(10 downto 5); end if;
            vd(3) <= p2_v; for k in 4 to 9 loop vd(k) <= vd(k - 1); end loop;
            ed(3) <= p2_e; ed(4) <= ed(3);
            -- 3: the slant ROM (slat table read)
            p3_lcb <= unsigned(C_DC_LCB(to_integer(p2_li)));
            lcbd(4) <= p3_lcb; for k in 5 to 9 loop lcbd(k) <= lcbd(k - 1); end loop;
            -- 4: slat words to the fabric
            p4_vt <= vt_q;
            -- 5: al = al13 << 3 -+ E (one adder: a - E = (a | 1) + not E, the low bits of a being 0)
            for j in 0 to 1 loop
                v_a := unsigned(p4_vt(16 * j + 12 downto 16 * j)) & "00" & p4_vt(16 * j + 15);
                if p4_vt(16 * j + 15) = '1' then v_e16 := not ed(4); else v_e16 := ed(4); end if;
                p5_al(j) <= v_a + v_e16;
            end loop;
            -- 6: fold to the quarter
            for j in 0 to 1 loop
                if p5_al(j)(14) = '1' then v_a := not p5_al(j); else v_a := p5_al(j); end if;
                sl_a(j) <= v_a(13 downto 6); p6_ix(j) <= v_a(13 downto 9); p6_dl(j) <= v_a(5 downto 2);
                p6_sd(j) <= p5_al(j)(14);
            end loop;
            -- 7: (slab ROM)
            p7_dl <= p6_dl; p7_sd <= p6_sd; p7_ix <= p6_ix;
            -- 8: the slab word to the fabric; the log-cos slope
            p8_w <= sl_q; p8_dl <= p7_dl; p8_sd <= p7_sd;
            for j in 0 to 1 loop
                p8_dlc(j) <= unsigned(C_DC_DLC(to_integer(p7_ix(j))));
            end loop;
            -- 9: B (Q.13) = B x 4 - (dl dB) >> 4; lc + (dl slope) >> 6; h
            for j in 0 to 1 loop
                v_db := resize(p8_dl(j) * unsigned(p8_w(j)(20 downto 16)), 9);
                p9_bf(j) <= shift_left(resize(unsigned(p8_w(j)(31 downto 21)), 14), 2) - resize(v_db(8 downto 4), 14);
                v_db := resize(p8_dl(j) * p8_dlc(j), 9);
                p9_lc(j) <= resize(unsigned(p8_w(j)(8 downto 0)), 10) + resize(v_db(8 downto 6), 10);
                p9_h(j) <= unsigned(p8_w(j)(15 downto 9));
            end loop;
            p9_sd <= p8_sd;
            -- 10: X = B - |u|; the edge strip's width 8 h (1 + m/2); the coating index
            for j in 0 to 1 loop
                if j = 0 then v_u := vd(9); else v_u := to_unsigned(8191, 13) - vd(9); end if;
                v_x := signed(resize(p9_bf(j), 16)) - signed(resize(v_u, 16));
                p10_x(j) <= v_x;
                v_h := shift_left(resize(p9_h(j), 11), 3);
                if r_mc(j) = '1' then p10_hx(j) <= v_h + shift_left(resize(p9_h(j), 11), 2); else p10_hx(j) <= v_h; end if;
                if p9_sd(j) = std_logic'(to_unsigned(j, 1)(0)) then p10_st(j) <= '1'; else p10_st(j) <= '0'; end if;
                v_l := resize(p9_lc(j), 11) + resize(lcbd(9), 11);
                if v_l > 511 then p10_lci(j) <= (others => '1'); else p10_lci(j) <= v_l(8 downto 0); end if;
            end loop;
            -- 11: the gated half (its own register: no self-add); the strip in eighths of a px
            for j in 0 to 1 loop
                p11_x(j) <= p10_x(j);
                if r_mc(2 + j) = '1' then p11_g(j) <= shift_right(p10_x(j), 1); else p11_g(j) <= (others => '0'); end if;
                v_h := shift_right(p10_hx(j), 8 - to_integer(r_ec(j)));
                if v_h > 255 then p11_hd(j) <= (others => '1'); else p11_hd(j) <= v_h(7 downto 0); end if;
            end loop;
            p11_lci <= p10_lci; p11_st <= p10_st;
            -- 12: x (1 + m/2)
            for j in 0 to 1 loop p12_x(j) <= p11_x(j) + p11_g(j); end loop;
            p12_lci <= p11_lci; p12_st <= p11_st; p12_hd <= p11_hd;
            -- 13: the window (eighths of a px, -256 .. 255); the coating tables' addresses
            for j in 0 to 1 loop
                v_t := shift_right(p12_x(j), 8 - to_integer(r_ec(2 + j)));
                if v_t > 255 then p13_sd(j) <= to_signed(255, 9);
                elsif v_t < -256 then p13_sd(j) <= to_signed(-256, 9);
                else p13_sd(j) <= v_t(8 downto 0); end if;
            end loop;
            ct_ra <= p12_lci; p13_st <= p12_st; p13_hd <= p12_hd;
            -- 14: the face's window (the strip side less the strip); coverage of the whole slab; the keyline
            for j in 0 to 1 loop
                if p13_st(j) = '1' then p14_sf(j) <= resize(p13_sd(j), 10) - signed(resize(p13_hd(j), 10));
                else p14_sf(j) <= resize(p13_sd(j), 10); end if;
                p14_ca(j) <= f_cov(p13_sd(j));
                v_t := abs(resize(p13_sd(j), 16));
                if v_t < 3 then v_k := to_unsigned(8, 4);
                elsif v_t < 11 then v_k := resize(unsigned(to_signed(11, 16) - v_t), 4);
                else v_k := (others => '0'); end if;
                p14_k(j) <= v_k;
            end loop;
            -- 15: the face's coverage; D to the fabric
            for j in 0 to 1 loop p15_cf(j) <= f_cov(p14_sf(j)); end loop;
            p15_ca <= p14_ca;
            if p14_k(0) > p14_k(1) then p15_k <= p14_k(0); else p15_k <= p14_k(1); end if;
            p15_d <= ct_q;
            -- 16: the weights in quarter-px steps (Gel: whole - edge / 2, Light: whole), the edge total
            v_ce5 := (others => '0');
            for j in 0 to 1 loop
                v_ca := p15_ca(j); v_cf := p15_cf(j);
                v_ce := v_ca - v_cf;
                v_ce5 := v_ce5 + resize(v_ce, 5);
                if r_light = '1' then v_w := v_ca; else v_w := v_ca - shift_right(v_ce, 1); end if;
                p16_w(j) <= shift_right(v_w + 1, 1);
            end loop;
            p16_ce <= v_ce5; p16_k <= p15_k; p16_d <= p15_d;
            -- 17: D x w (w 0 .. 4); the edge term (Gel grey density / Light glow, 50 an eighth) and the keyline
            for j in 0 to 1 loop
                for ch in 0 to 2 loop
                    if p16_w(j)(2) = '1' then
                        p17_lo(3 * j + ch) <= shift_left(resize(unsigned(p16_d(j)(23 - 8 * ch downto 16 - 8 * ch)), 12), 2);
                    else
                        p17_lo(3 * j + ch) <= f_d3(unsigned(p16_d(j)(23 - 8 * ch downto 16 - 8 * ch)), p16_w(j)(1 downto 0));
                    end if;
                end loop;
            end loop;
            p17_grey <= resize(shift_left(resize(p16_ce, 10), 5) + shift_left(resize(p16_ce, 10), 4)
                               + shift_left(resize(p16_ce, 10), 1), 10);
            if r_lead = '1' then p17_lk <= resize(p16_k * to_unsigned(400, 9), 12); else p17_lk <= (others => '0'); end if;
            -- 18: D_A w_A + D_B w_B
            for ch in 0 to 2 loop
                p18_sa(ch) <= resize(p17_lo(ch), 14) + resize(p17_lo(3 + ch), 14);
            end loop;
            p18_grey <= p17_grey; p18_lk <= p17_lk;
            -- 19: the sum: 2 (D_A w_A + D_B w_B) + the edge term
            for ch in 0 to 2 loop
                p19_b(ch) <= shift_left(p18_sa(ch), 1) + resize(p18_grey, 14);
            end loop;
            p19_lk <= p18_lk;
            -- 20: the keyline (Gel adds density, Light takes light away, never below 0)
            for ch in 0 to 2 loop
                if r_light = '1' then
                    v_sm := signed(resize(p19_b(ch), 16)) - signed(resize(p19_lk, 16));
                    if v_sm(15) = '1' then p20_sm(ch) <= (others => '0'); else p20_sm(ch) <= unsigned(v_sm(14 downto 0)); end if;
                else
                    p20_sm(ch) <= resize(p19_b(ch), 15) + resize(p19_lk, 15);
                end if;
            end loop;
            -- 21: the exp address: sum >> 4 (+ the light table's tint, Gel), clamped
            for ch in 0 to 2 loop
                v_ix := p20_sm(ch)(14 downto 4);
                if r_light = '0' then
                    if ch = 0 then v_ix := v_ix + 2; elsif ch = 1 then v_ix := v_ix + 4; else v_ix := v_ix + 8; end if;
                end if;
                if v_ix > 511 then ex_a(ch) <= (others => '1'); else ex_a(ch) <= v_ix(8 downto 0); end if;
            end loop;
            -- 22 ROM, 23 fabric, 24 Light inverts
            ex_r <= ex_q;
            for ch in 0 to 2 loop
                if r_light = '1' then p24_c(ch) <= to_unsigned(1023, 10) - unsigned(ex_r(ch));
                else p24_c(ch) <= unsigned(ex_r(ch)); end if;
            end loop;
            -- 25, 26: the matrix (U = Cr, V = Cb)
            v_r := signed(resize(p24_c(0), 20)); v_gg := signed(resize(p24_c(1), 20)); v_bb := signed(resize(p24_c(2), 20));
            p25_y1 <= shift_left(v_r, 6);
            p25_y2 <= shift_left(v_gg, 7) + 16384;
            p25_y3 <= shift_left(v_bb, 4) + shift_left(v_bb, 3);
            v_r := signed(resize(p24_c(0)(9 downto 2), 20)); v_gg := signed(resize(p24_c(1)(9 downto 2), 20));
            v_bb := signed(resize(p24_c(2)(9 downto 2), 20));
            p25_u1 <= shift_left(v_r, 7) - shift_left(v_r, 4) + 32768;
            p25_u2 <= shift_left(v_gg, 6) + shift_left(v_gg, 5);
            p25_u3 <= shift_left(v_bb, 4);
            p25_v1 <= shift_left(v_r, 5);
            p25_v2 <= shift_left(v_gg, 6) + shift_left(v_gg, 4);
            p25_v3 <= shift_left(v_bb, 7) - shift_left(v_bb, 4) + 32768;
            v_y := p25_y1 + p25_y2 + p25_y3;
            v_uu := p25_u1 - p25_u2 - p25_u3;
            v_vv := p25_v3 - p25_v1 - p25_v2;
            p26_y <= unsigned(v_y(17 downto 8));
            p26_u <= unsigned(v_uu(15 downto 6));
            p26_v <= unsigned(v_vv(15 downto 6));
            -- 27: black outside the generated avid
            if av(C_D0 + 26) = '0' then
                s_y11 <= to_unsigned(64, 10); s_u11 <= to_unsigned(512, 10); s_v11 <= to_unsigned(512, 10);
            else
                s_y11 <= p26_y; s_u11 <= p26_u; s_v11 <= p26_v;
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [F] Output conditioning: [1 2 1]/4 on Y, U and V (neutral outside the
    -- row), luma 13/16 above black, the blanking gate (stages 28 .. 30)
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_d1(0) <= s_y11; s_d1(1) <= s_u11; s_d1(2) <= s_v11;
            s_d2 <= s_d1;
            v_s := resize(s_y11, 12) + shift_left(resize(s_d1(0), 12), 1) + resize(s_d2(0), 12);
            s_y13 <= v_s(11 downto 2);
            v_s := resize(s_u11, 12) + shift_left(resize(s_d1(1), 12), 1) + resize(s_d2(1), 12);
            s_u13 <= v_s(11 downto 2);
            v_s := resize(s_v11, 12) + shift_left(resize(s_d1(2), 12), 1) + resize(s_d2(2), 12);
            s_v13 <= v_s(11 downto 2);
            if s_y13 > 64 then v_dl := s_y13 - 64; else v_dl := (others => '0'); end if;
            if av(C_AV - 1) = '1' then
                s_y14 <= s_y13 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_u14 <= s_u13; s_v14 <= s_v13;
            else
                s_y14 <= to_unsigned(64, 10); s_u14 <= to_unsigned(512, 10); s_v14 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y14);
    data_out.u       <= std_logic_vector(s_u14);
    data_out.v       <= std_logic_vector(s_v14);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= data_in.field_n;
    data_out.avid    <= av(C_AV);

end architecture dichroic;