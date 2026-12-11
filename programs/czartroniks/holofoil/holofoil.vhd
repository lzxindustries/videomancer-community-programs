-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Holofoil v0.1.0 -- Patchbay: rainbow holographic foil lit by a moving lamp, the camera stamped in.
--
-- The patch:
--   facet selector (polar module about the screen centre: a serial vectoring CORDIC per 16 px, interpolated;
--     rotated-ramp lattices; window comparators) -> a facet id and a groove-normal angle phi per pixel
--     (K4: pinwheel, sunburst, diamonds, fish scales, CD, dot matrix, stars, brushed)
--   lamp vector (K1 / K2 place the lamp, the K5 LFO pair circles it, a slow LFO breathes the bands): a second
--     serial CORDIC turns w = (lamp - pixel) (Near) or (lamp - centre) (Far) into its angle psi and distance r,
--     |w| = r / sqrt(r^2 + h^2) (a table, in the log domain)
--   compare, in the log domain (no multiplier): log lambda_1 = log(d T) + log |w| + log |cos(phi - psi)|
--     (d = groove spacing K3, T = P12 Tilt)
--   window comparators + priority encoder (code ROM): the lowest order m = 1..4 with 400 <= lambda_1 / m < 712
--   spectral colourizer: 14 flat steps per order (orders 2..4 fainter), silver where no order lands, a white glint
--     under the lamp
--   keyer: dark lines on facet borders, fine lines between colour steps, a light lip on the lamp side (Embossed)
--   camera (or Osc) -> 8-px box -> x K6 -> vertical slew (1/8) -> two horizontal slews (1/8) -> four tone levels; the three
--     lighter levels replace the facets with smooth plates of their own (groove angle 0.25 rad + 22.5 deg a level)
--
--   K1  Lamp X      K2  Lamp Y      K3  Pitch (groove spacing, exponential)      K4  Pattern (8 foils, stepped)
--   K5  Orbit (bipolar, deadband: the lamp circles its K1 / K2 point)            K6  Camera (stamp strength)
--   S7  Lamp Near / Far    S8  Foil Silver / Gold    S9  Orders First / All    S10 Surface Flat / Embossed
--   S11 Source Video / Osc    P12 TILT: mostly silver (0 %) .. about half the facets lit (55 %) .. all ablaze
--
-- Engine:
--   per field (vblank zone): glides, the orbit / breath LFOs (sine table), the lamp position, log(d T).
--   per line (computes the NEXT row while the current one is shown, into the idle bank of a two-bank sample RAM):
--     121 samples (HD) of 16 clocks, both CORDICs in parallel (8 full + 6 y-only iterations), then the lamp
--     distance's leading-one normalise and the G table: one sample word {theta, psi, log A, ring, glint}.
--   per pixel: five interpolators, the facet patterns, phi - psi, -log|cos| ROM, one subtraction, code ROM,
--     palette ROM, keyer (line store of {facet tag, code, edge bits}), one blend, output conditioning
--     (chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 and 13/16), the blanking gate.  Generated avid; one latency;
--     virtual 1080-line coordinates.  Colours in the hardware convention (U = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.holofoil_pkg.all;
use work.all;

architecture holofoil of program_top is
    constant C_LAT : integer := 40;   -- the pixel pipeline: the output register is stage 40
    -- The output conditioning centres output pixel g on stage-36 pixel g four stages later (stage 44 in the avid
    -- count), and the generated avid starts 4 clocks after the source's, so the picture leaves 48 clocks after the
    -- source: the syncs leave at 48 and the output avid / blanking gate follow the filters' centre (v0.1.0 sent
    -- the syncs at 40 and the avid at 40: the picture sat 8 px right of the source frame, black strip at the left)
    constant C_AVO : integer := 44;   -- output avid = av(44), level with the filters' centre
    constant C_SYL : integer := 48;   -- sync latency = processing_delay_clks

    -- timing-ID steps: virtual lines per real line (Q8), half virtual px per real px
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
    -- diamonds' row shift (Q.2.8 per row: 0.58 x the virtual lines a row x 4 x 256)
    function f_ldk(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(2640, 12);
            when 4          => return to_unsigned(1336, 12);
            when 8          => return to_unsigned(2227, 12);
            when 12         => return to_unsigned(1114, 12);
            when 5 | 6 | 14 => return to_unsigned(891, 12);
            when 1 | 2 | 10 => return to_unsigned(1188, 12);
            when others     => return to_unsigned(594, 12);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- v mod 3 for 0 .. 15, and (a + b) mod 3 for a, b in 0 .. 2 (tables: a divider here cost 21 ns)
    function f_m3(v : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(v) is
            when 0 | 3 | 6 | 9 | 12 | 15 => return "00";
            when 1 | 4 | 7 | 10 | 13     => return "01";
            when others                  => return "10";
        end case;
    end function;
    function f_m3add(a, b : unsigned(1 downto 0)) return unsigned is
        variable v : unsigned(3 downto 0);
    begin
        v := a & b;
        case to_integer(v) is
            when 0 | 6 | 9  => return "00";
            when 1 | 4 | 10 => return "01";
            when others     => return "10";
        end case;
    end function;
    -- the diamonds' groove angle: (5215 if the lattices' cell parities differ, else 1043) + 196 x the nudge
    function f_dph(c : std_logic; d : unsigned(2 downto 0)) return unsigned is
        variable v : unsigned(3 downto 0);
    begin
        v := c & d;
        case to_integer(v) is
            when 0  => return to_unsigned(1043, 14);
            when 1  => return to_unsigned(1239, 14);
            when 2  => return to_unsigned(1435, 14);
            when 3  => return to_unsigned(1631, 14);
            when 4  => return to_unsigned(1827, 14);
            when 5  => return to_unsigned(2023, 14);
            when 6  => return to_unsigned(2219, 14);
            when 7  => return to_unsigned(2415, 14);
            when 8  => return to_unsigned(5215, 14);
            when 9  => return to_unsigned(5411, 14);
            when 10 => return to_unsigned(5607, 14);
            when 11 => return to_unsigned(5803, 14);
            when 12 => return to_unsigned(5999, 14);
            when 13 => return to_unsigned(6195, 14);
            when 14 => return to_unsigned(6391, 14);
            when others => return to_unsigned(6587, 14);
        end case;
    end function;
    -- ones in three bits
    function f_pc3(v : std_logic_vector(2 downto 0)) return unsigned is
    begin
        case v is
            when "000"                 => return "00";
            when "001" | "010" | "100" => return "01";
            when "111"                 => return "11";
            when others                => return "10";
        end case;
    end function;
    -- 3-bit shade hash of two small indices (the adds carry the mixing)
    function f_hash(a, b : unsigned(5 downto 0)) return unsigned is
        variable v : unsigned(7 downto 0);
    begin
        v := (resize(a, 8) + shift_left(resize(a, 8), 2)) + ((resize(b, 8) + shift_left(resize(b, 8), 1)) + 5);
        v := v xor shift_right(v, 3);
        return v(2 downto 0);
    end function;
    -- the orbit speed mantissa 128 x 2^(i / 16)
    function f_mant(i : unsigned(3 downto 0)) return unsigned is
        type t_m is array (0 to 15) of integer;
        constant C_M : t_m := (128, 134, 140, 146, 152, 159, 166, 173, 181, 189, 197, 206, 215, 225, 235, 245);
    begin
        return to_unsigned(C_M(to_integer(i)), 8);
    end function;
    -- quarter-wave address of sin(a) (a in 16-bit turns, 1024 steps a turn)
    function f_qidx(a : unsigned(15 downto 0)) return unsigned is
    begin
        if a(14) = '1' then return not a(13 downto 6); else return a(13 downto 6); end if;
    end function;
    -- the pinwheel's groove angle offset: -3584 - 512 ro + 913 m3 (mod 2^14), m3 = 0 .. 2
    function f_pwc(ro : std_logic; m3 : unsigned(1 downto 0)) return unsigned is
    begin
        case to_integer(m3) is
            when 0 =>      if ro = '1' then return to_unsigned(12288, 14); else return to_unsigned(12800, 14); end if;
            when 1 =>      if ro = '1' then return to_unsigned(13201, 14); else return to_unsigned(13713, 14); end if;
            when others => if ro = '1' then return to_unsigned(14114, 14); else return to_unsigned(14626, 14); end if;
        end case;
    end function;
    -- the stars' facet groove normals (edge normals of the two thin diamonds), 14-bit turns
    function f_star(f : unsigned(2 downto 0)) return unsigned is
        type t_s is array (0 to 7) of integer;
        constant C_S : t_s := (3457, 12927, 4735, 11649, 639, 7553, 15745, 8831);
    begin
        return to_unsigned(C_S(to_integer(f)), 14);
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

    -- [A] generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- sync delays: a 64-entry ring in block RAM (read C_SYL - 2 behind the write, then one fabric register)
    type t_syr is array (0 to 63) of std_logic_vector(3 downto 0);
    signal syr : t_syr := (others => "1111");
    attribute no_rw_check of syr : signal is true;
    signal sy_wp : unsigned(5 downto 0) := to_unsigned(C_SYL - 2, 6);
    signal sy_rp : unsigned(5 downto 0) := (others => '0');
    signal sy_q, sy_f : std_logic_vector(3 downto 0) := "1111";
    signal av : std_logic_vector(0 to C_AVO) := (others => '0');   -- av(k) = the generated avid k clocks back

    -- [B] switches (field latched)
    signal s_far, s_gold, s_all, s_emb, s_src : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [C] per-field sequencer
    signal s_first : std_logic := '1';
    signal s_g1 : unsigned(12 downto 0) := to_unsigned(327 * 8, 13);
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(341 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(640 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(563 * 8, 13);
    signal z_gp : unsigned(1 downto 0) := "00";
    signal z_gc : unsigned(2 downto 0) := "000";
    signal z_grun : std_logic := '0';
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_k4 : unsigned(9 downto 0) := (others => '0');
    signal c_pat : unsigned(2 downto 0) := "000";
    signal s_oneg, s_ozero : std_logic := '0';
    signal s_oav : unsigned(9 downto 0) := (others => '0');
    signal s_ol  : unsigned(9 downto 0) := (others => '0');
    signal s_sp  : unsigned(15 downto 0) := (others => '0');
    signal s_se  : unsigned(3 downto 0) := (others => '0');
    signal c_po  : unsigned(15 downto 0) := (others => '0');
    signal c_ph  : unsigned(15 downto 0) := (others => '0');
    signal sn_ra : unsigned(7 downto 0) := (others => '0');
    signal sn_q, sn_f : std_logic_vector(15 downto 0) := (others => '0');
    signal z_sa : unsigned(7 downto 0) := (others => '0');
    signal sn_neg : std_logic := '0';
    signal c_ox, c_oy : signed(10 downto 0) := (others => '0');       -- orbit offset, Q.2
    signal c_br  : signed(6 downto 0) := (others => '0');             -- breath, log units
    signal z_t1, z_t2 : unsigned(12 downto 0) := (others => '0');
    signal c_lx  : signed(13 downto 0) := to_signed(-904, 14);       -- the lamp, Q.2 virtual px about the centre
    signal c_ly  : signed(13 downto 0) := to_signed(-712, 14);
    signal c_sx  : std_logic := '0';                                  -- lip toward the lamp: +x
    signal c_ld  : signed(11 downto 0) := to_signed(804, 12);        -- 256 log2(d T / nm) - 2048
    signal c_laf : signed(11 downto 0) := to_signed(359, 12);        -- Far: c_ld - 445 (|w| = 0.3)
    signal c_gc  : unsigned(7 downto 0) := (others => '1');           -- camera gain
    signal c_off : unsigned(10 downto 0) := (others => '0');          -- camera offset (K6 < 100 %)
    signal c_x0  : signed(13 downto 0) := to_signed(-3838, 14);      -- sample 0's X, Q.2
    signal c_xst : unsigned(7 downto 0) := to_unsigned(64, 8);        -- sample step, Q.2
    signal c_n   : unsigned(6 downto 0) := to_unsigned(120, 7);       -- samples 0 .. n
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);      -- Osc row step

    ---------------------------------------------------------------------------
    -- [E] line engine
    signal e_run : std_logic := '0';
    signal e_c   : unsigned(3 downto 0) := (others => '0');
    signal e_j   : unsigned(6 downto 0) := (others => '0');
    signal e_wb  : std_logic := '0';
    signal e_vy  : unsigned(19 downto 0) := (others => '0');          -- next row's virtual y, Q8
    signal e_x   : signed(13 downto 0) := (others => '0');            -- the slot's sample X, Q.2
    signal e_y   : signed(13 downto 0) := (others => '0');            -- the run's row Y, Q.2
    signal cq_ld, cq_x, cq_y : std_logic := '0';
    signal cq_sh : unsigned(2 downto 0) := (others => '0');
    signal cq_ai : unsigned(3 downto 0) := (others => '0');
    signal cl_x, cl_y, cf_x, cf_y : signed(17 downto 0) := (others => '0');
    signal cl_z, cf_z : unsigned(15 downto 0) := (others => '0');
    signal o_th, o_ps : unsigned(13 downto 0) := (others => '0');
    signal o_rr  : unsigned(11 downto 0) := (others => '0');
    signal o_ro  : unsigned(5 downto 0) := (others => '0');
    signal o_la  : signed(11 downto 0) := (others => '0');
    signal o_tiny : std_logic := '0';
    signal n_sh  : unsigned(14 downto 0) := (others => '0');
    signal n_cnt : unsigned(2 downto 0) := (others => '0');
    signal g_ra  : unsigned(9 downto 0) := (others => '0');
    signal g_q, g_f : std_logic_vector(11 downto 0) := (others => '0');
    signal z_lt  : unsigned(9 downto 0) := to_unsigned(522, 10);
    signal z_ld  : signed(11 downto 0) := to_signed(804, 12);

    -- [D] sample RAM: two banks of 128 x 64 {theta 14 | psi 14 | log A 12 | ring 12 | glint 6 | 0}
    type t_sr is array (0 to 255) of std_logic_vector(63 downto 0);
    signal sr : t_sr := (others => (others => '0'));
    attribute no_rw_check of sr : signal is true;
    signal sr_ra, sr_wa : unsigned(7 downto 0) := (others => '0');
    signal sr_q, sr_f : std_logic_vector(63 downto 0) := (others => '0');
    signal sr_wd : std_logic_vector(63 downto 0);
    signal sr_we : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [S] source: Osc lattice; camera cell store (one 12-bit vertical-slew state per 8-pixel cell)
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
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
    signal s_lav   : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc   : unsigned(10 downto 0) := (others => '0');
    signal s_ma    : unsigned(11 downto 0) := (others => '0');         -- serial gain: 2 x the cell sum
    signal s_mb    : unsigned(7 downto 0) := (others => '0');          -- the gain (shifting right)
    signal s_mp    : unsigned(12 downto 0) := (others => '0');         -- the product / 128 (shifting right)
    signal s_mk    : unsigned(3 downto 0) := (others => '0');          -- 8 .. 0: steps left
    signal s_cur, s_old : unsigned(11 downto 0) := (others => '0');
    signal s_new   : unsigned(11 downto 0) := (others => '0');
    signal s_wf, s_wf2 : std_logic := '0';
    signal s_pfin  : unsigned(12 downto 0) := (others => '0');
    signal s_old2  : unsigned(11 downto 0) := (others => '0');
    signal s_fcell2 : unsigned(7 downto 0) := (others => '0');
    signal s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(15 downto 0) := (others => '0');
    signal s_hs    : unsigned(12 downto 0) := (others => '0');
    signal s_lev   : unsigned(1 downto 0) := (others => '0');          -- camera tone level 0 .. 3

    ---------------------------------------------------------------------------
    -- [P] pixel path (names: the stage whose avid av(k) the value belongs to)
    signal d_bank : std_logic := '0';
    signal r_c    : unsigned(11 downto 0) := (others => '0');
    signal r_run  : std_logic := '0';
    signal r_sr   : std_logic_vector(3 downto 1) := (others => '0');
    signal r_one  : std_logic := '0';
    signal s_pth, s_pps : unsigned(13 downto 0) := (others => '0');
    signal s_pla  : signed(11 downto 0) := (others => '0');
    signal s_prr  : unsigned(11 downto 0) := (others => '0');
    signal s_pro  : unsigned(5 downto 0) := (others => '0');
    signal i_th, i_ps : unsigned(17 downto 0) := (others => '0');
    signal i_dth, i_dps : signed(13 downto 0) := (others => '0');
    signal i_la   : signed(15 downto 0) := (others => '0');
    signal i_dla  : signed(12 downto 0) := (others => '0');
    signal i_rr   : unsigned(15 downto 0) := (others => '0');
    signal i_drr  : signed(12 downto 0) := (others => '0');
    signal i_ro   : unsigned(9 downto 0) := (others => '0');
    signal i_dro  : signed(6 downto 0) := (others => '0');
    -- lattices (stage 20)
    signal la_ph, lb_ph : unsigned(11 downto 0) := (others => '0');
    signal la_c, lb_c   : unsigned(7 downto 0) := (others => '0');
    signal la_s, lb_s   : unsigned(17 downto 0) := (others => '0');    -- the row's start phase, Q.2.8
    signal la_sc, lb_sc : unsigned(7 downto 0) := (others => '0');
    signal ly_ph : unsigned(15 downto 0) := (others => '0');
    signal ly_c  : unsigned(7 downto 0) := (others => '0');
    signal l_pw  : unsigned(11 downto 0) := to_unsigned(640, 12);
    signal l_py  : unsigned(15 downto 0) := to_unsigned(20480, 16);
    signal l_dx  : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal l_dk  : unsigned(11 downto 0) := to_unsigned(594, 12);
    signal l_q0  : unsigned(9 downto 0) := to_unsigned(2, 10);
    signal l_c0  : std_logic := '0';
    signal l_row : unsigned(10 downto 0) := (others => '0');
    -- per-row constants
    signal r_o2, r_o2l : unsigned(9 downto 0) := (others => '0');      -- scales: |o2| own / lower (Q.2)
    signal r_t2, r_t2l : unsigned(9 downto 0) := (others => '0');      -- x tan 22.5
    signal r_hw  : unsigned(8 downto 0) := (others => '0');            -- lower scale's half width
    signal r_oy  : unsigned(11 downto 0) := (others => '0');           -- stars: |oy|
    signal r_sal : unsigned(11 downto 0) := (others => '0');           -- stars: thresholds on la_ph
    signal r_sah, r_sbl, r_sbh, r_sch, r_scl : unsigned(9 downto 0) := (others => '0');
    signal r_thw : unsigned(9 downto 0) := (others => '0');            -- scales: 640 - r_hw
    signal r_oyn : std_logic := '0';
    signal r_bj  : unsigned(2 downto 0) := (others => '0');            -- brushed jitter
    -- stage 21
    signal p21_th : unsigned(13 downto 0) := (others => '0');
    signal p21_k  : unsigned(3 downto 0) := (others => '0');
    signal p21_rg : unsigned(3 downto 0) := (others => '0');
    signal p21_k48 : unsigned(5 downto 0) := (others => '0');
    signal p21_pw : unsigned(13 downto 0) := (others => '0');          -- pinwheel offset
    signal p21_dph : unsigned(13 downto 0) := (others => '0');         -- diamonds angle
    signal p21_q  : unsigned(3 downto 0) := (others => '0');
    signal p21_oa, p21_ol, p21_toa, p21_tol : unsigned(9 downto 0) := (others => '0');
    signal p21_u2, p21_hi : std_logic := '0';
    signal p21_sa, p21_sb, p21_sh, p21_sxp : std_logic := '0';
    signal p21_c0 : std_logic_vector(2 downto 0) := (others => '0');   -- lac(0), lbc(0), lyc(0)
    signal p21_lev : unsigned(1 downto 0) := (others => '0');
    signal p21_ha, p21_hb : unsigned(5 downto 0) := (others => '0');
    -- stage 22
    signal p22_phi : unsigned(13 downto 0) := (others => '0');
    signal p22_tag : unsigned(3 downto 0) := (others => '0');
    signal p22_sh  : unsigned(2 downto 0) := (others => '0');
    -- pipeline carries
    type t_s14 is array (21 to 22) of unsigned(13 downto 0);
    signal pps : t_s14 := (others => (others => '0'));
    type t_la is array (21 to 25) of signed(11 downto 0);
    signal pla : t_la := (others => (others => '0'));
    type t_r6 is array (21 to 32) of unsigned(5 downto 0);
    signal pro : t_r6 := (others => (others => '0'));
    type t_tag is array (23 to 30) of unsigned(3 downto 0);
    signal ptag : t_tag := (others => (others => '0'));
    type t_sh is array (23 to 29) of unsigned(2 downto 0);
    signal psh : t_sh := (others => (others => '0'));
    signal p23_ca : unsigned(9 downto 0) := (others => '0');
    signal lc_q, lc_f : std_logic_vector(9 downto 0) := (others => '0');
    signal p26_ix : signed(12 downto 0) := (others => '0');
    signal code_a : unsigned(9 downto 0) := (others => '0');
    signal p27_hi, p28_hi, p29_hi : std_logic := '0';
    signal code_q, code_f : std_logic_vector(5 downto 0) := (others => '0');
    signal p30_code : unsigned(5 downto 0) := (others => '0');
    signal pal_a : unsigned(7 downto 0) := (others => '0');
    signal pal_q, pal_f : std_logic_vector(31 downto 0) := (others => '0');
    -- keyer
    type t_ls is array (0 to 2047) of std_logic_vector(7 downto 0);
    signal ls : t_ls := (others => (others => '0'));
    attribute no_rw_check of ls : signal is true;
    signal ls_ra, ls_wa : unsigned(10 downto 0) := (others => '0');
    signal ls_q, ls_f, ls_wd : std_logic_vector(7 downto 0) := (others => '0');
    signal ls_we : std_logic := '0';
    signal k_x27, k_x31 : unsigned(10 downto 0) := (others => '0');
    signal k_top : std_logic := '1';
    signal k31_tag : unsigned(3 downto 0) := (others => '0');
    signal k31_c1  : std_logic := '0';
    signal k31_e, k31_st, k31_ea, k31_ea2, k31_sta : std_logic := '0';
    signal k_e0, k_e1, k_e2, k_s0, k_s1 : std_logic_vector(2 downto 0) := (others => '0');
    signal k33_ne : unsigned(2 downto 0) := (others => '0');
    signal k33_ns : unsigned(2 downto 0) := (others => '0');
    signal k33_lip : std_logic := '0';
    -- compose
    type t_c30 is array (33 to 35) of std_logic_vector(29 downto 0);
    signal pcol : t_c30 := (others => (others => '0'));
    signal p34_k  : unsigned(4 downto 0) := (others => '0');
    signal p34_tu, p34_tv : unsigned(9 downto 0) := (others => '0');
    signal p34_dy : signed(10 downto 0) := (others => '0');
    signal p35_sy, p35_ty : signed(12 downto 0) := (others => '0');
    signal p34_kc : unsigned(1 downto 0) := (others => '0');
    signal p35_u, p35_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y36, s_u36, s_v36 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal p33_gl : unsigned(4 downto 0) := (others => '0');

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
    signal s_y37, s_y38, s_u38, s_v38 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y39, s_u39, s_v39 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_dl38 : unsigned(9 downto 0) := (others => '0');
    signal s_y40 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u40, s_v40 : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_roms : process(clk)
    begin
        if rising_edge(clk) then
            g_q    <= C_HF_G(to_integer(g_ra));
            lc_q   <= C_HF_LC(to_integer(p23_ca));
            code_q <= C_HF_CODE(to_integer(code_a));
            pal_q  <= C_HF_PAL(to_integer(pal_a));
            sn_q   <= C_HF_SIN(to_integer(sn_ra));
        end if;
    end process p_roms;

    sr_wd <= std_logic_vector(o_th) & std_logic_vector(o_ps) & std_logic_vector(o_la)
             & std_logic_vector(o_rr) & std_logic_vector(o_ro) & "000000";

    p_sram : process(clk)
    begin
        if rising_edge(clk) then
            sr_q <= sr(to_integer(sr_ra));
            if sr_we = '1' then sr(to_integer(sr_wa)) <= sr_wd; end if;
        end if;
    end process p_sram;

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

    p_syr : process(clk)
    begin
        if rising_edge(clk) then
            syr(to_integer(sy_wp)) <= '1' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            sy_q <= syr(to_integer(sy_rp));
            sy_f <= sy_q;
            sy_wp <= sy_wp + 1; sy_rp <= sy_rp + 1;
        end if;
    end process p_syr;

    -- chroma box input, 8 samples back
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= cring(to_integer(s_dr));
            cring(to_integer(s_dp)) <= std_logic_vector(s_u36(9 downto 2)) & std_logic_vector(s_v36(9 downto 2));
            s_fa <= s_qa;
        end if;
    end process p_cring;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] SWITCHES + [C] THE PER-FIELD SEQUENCER
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_s : signed(10 downto 0);
        variable v_z : unsigned(9 downto 0);
        variable v_a : unsigned(15 downto 0);
        variable v_w : unsigned(13 downto 0);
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
                s_far  <= registers_in(6)(0);
                s_gold <= registers_in(6)(1);
                s_all  <= registers_in(6)(2);
                s_emb  <= registers_in(6)(3);
                s_src  <= registers_in(6)(4);
                s_xs   <= s_xsr;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
                -- the Osc's row step: 121 / 256 virtual px a line x the virtual lines a row
                case to_integer(unsigned(s_tid)) is
                    when 0          => s_oys <= to_unsigned(538, 10);
                    when 4          => s_oys <= to_unsigned(272, 10);
                    when 8          => s_oys <= to_unsigned(454, 10);
                    when 12         => s_oys <= to_unsigned(227, 10);
                    when 5 | 6 | 14 => s_oys <= to_unsigned(182, 10);
                    when 1 | 2 | 10 => s_oys <= to_unsigned(242, 10);
                    when others     => s_oys <= to_unsigned(121, 10);
                end case;
            end if;
            g_wm1 <= s_w - 1;

            -- K4 Pattern: a register under 8 is the label index (program load); else 8 zones of 128 with
            -- hysteresis (a new zone latches 8 counts inside it), the two ends exempt
            s_k4 <= unsigned(registers_in(3));
            if s_k4 < 8 then
                c_pat <= s_k4(2 downto 0);
            elsif s_k4(9 downto 7) /= c_pat then
                if (s_k4(6 downto 3) /= "0000" and s_k4(6 downto 3) /= "1111")
                   or s_k4(9 downto 7) = "000" or s_k4(9 downto 7) = "111" then
                    c_pat <= s_k4(9 downto 7);
                end if;
            end if;

            -- shared glide (1/8 of the gap per field, +-2 deadband; the first field takes the knobs whole)
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_g1; s_gr <= unsigned(registers_in(0));
                            when 1      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= s_g3; s_gr <= unsigned(registers_in(2));
                            when 3      => s_gm <= s_g5; s_gr <= unsigned(registers_in(4));
                            when 4      => s_gm <= s_g6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= s_gp; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_first = '1' then
                            null;
                        elsif s_gd > 16 or s_gd < -16 then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        case to_integer(z_gc) is
                            when 0      => s_g1 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 1      => s_g2 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 2      => s_g3 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 3      => s_g5 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 4      => s_g6 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when others => s_gp <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                        end case;
                        z_gp <= "00";
                        if z_gc = 5 then z_grun <= '0'; s_first <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            sn_f <= sn_q;
            if s_zone = '1' and s_zc >= 44 and s_zc < 60 then sn_ra <= z_sa; else sn_ra <= '0' & ly_ph(14 downto 8); end if;
            if s_zone = '1' then
                case to_integer(s_zc) is
                    -- K5 Orbit (Hypnos decode): |v - 512| < 24 still; else 2^-13 .. 2^-5 turn a field
                    when 30 =>
                        v_s := signed(resize(s_g5(12 downto 3), 11)) - 512;
                        s_oneg <= v_s(10);
                        s_oav <= unsigned(resize(abs(v_s), 10));
                    when 31 =>
                        if s_oav < 24 then s_ozero <= '1'; s_ol <= (others => '0');
                        else s_ozero <= '0'; s_ol <= s_oav - 24; end if;
                    when 32 =>
                        s_ol <= s_ol + shift_right(s_ol, 4);
                    when 33 =>
                        s_sp <= resize(f_mant(s_ol(5 downto 2)), 16);
                        s_se <= s_ol(9 downto 6);
                    when 34 to 42 =>
                        if s_se /= 0 then s_sp <= shift_left(s_sp, 1); s_se <= s_se - 1; end if;
                    when 43 =>
                        if s_ozero = '0' then
                            if s_oneg = '1' then c_po <= c_po - resize(s_sp(15 downto 4), 16);
                            else c_po <= c_po + resize(s_sp(15 downto 4), 16); end if;
                        end if;
                        c_ph <= c_ph + 47;
                    -- the orbit (cos, sin) and the breath (sin) from the quarter-wave table
                    when 44 =>
                        v_a := c_po + 16384;
                        z_sa <= f_qidx(v_a); sn_neg <= v_a(15);
                    when 48 =>
                        if sn_neg = '1' then c_ox <= -signed(resize(unsigned(sn_f(15 downto 7)), 11));
                        else c_ox <= signed(resize(unsigned(sn_f(15 downto 7)), 11)); end if;
                        z_sa <= f_qidx(c_po); sn_neg <= c_po(15);
                    when 52 =>
                        if sn_neg = '1' then c_oy <= -signed(resize(unsigned(sn_f(15 downto 7)), 11));
                        else c_oy <= signed(resize(unsigned(sn_f(15 downto 7)), 11)); end if;
                        z_sa <= f_qidx(c_ph); sn_neg <= c_ph(15);
                    when 54 =>
                        z_ld <= to_signed(26, 12) + signed(resize(s_g3(12 downto 4), 12)) + signed(resize(z_lt, 12));
                    when 56 =>
                        if sn_neg = '1' then c_br <= -signed(resize(unsigned(sn_f(15 downto 11)), 7));
                        else c_br <= signed(resize(unsigned(sn_f(15 downto 11)), 7)); end if;
                        -- the lamp: K1 -> +-960 px, K2 -> +-540 px (Q.2), before the orbit
                        z_t1 <= s_g1 - shift_right(s_g1, 4);
                        z_t2 <= shift_right(s_g2, 1) + shift_right(s_g2, 5);
                    when 57 =>
                        c_lx <= signed(resize(z_t1, 14)) - 3840 + resize(c_ox, 14);
                        c_ly <= signed(resize(z_t2, 14)) - 2160 + resize(c_oy, 14);
                    when 58 =>
                        c_sx <= not c_lx(13);
                        -- log(d T): 794 + (k3 - 512) / 2 + log T + breath (z_lt = log T + 512)
                        c_ld <= z_ld + resize(c_br, 12);
                    when 59 =>
                        c_laf <= c_ld - 445;
                        -- camera: gain = K6; offset 2.75 (255 - gain) pulls the tone toward 0.2
                        c_gc <= s_g6(12 downto 5);
                        v_z := resize(not s_g6(12 downto 5), 10);
                        c_off <= resize(shift_left(resize(v_z, 11), 1) + shift_right(resize(v_z, 11), 1)
                                        + shift_right(resize(v_z, 11), 2), 11);
                    when 60 =>
                        -- samples: n segments; sample 0 at the first pixel's centre: X0 = (1 - W) xs, step 32 xs
                        c_n <= resize(shift_right(s_w + 15, 4), 7);
                        v_w := resize(g_wm1, 14);
                        case to_integer(s_xs) is
                            when 4 =>
                                c_x0 <= -signed(shift_left(v_w, 2)); c_xst <= to_unsigned(128, 8);
                            when 3 =>
                                c_x0 <= -signed(shift_left(v_w, 1) + v_w); c_xst <= to_unsigned(96, 8);
                            when others =>
                                c_x0 <= -signed(shift_left(v_w, 1)); c_xst <= to_unsigned(64, 8);
                        end case;
                    when others => null;
                end case;
            end if;

            av(1 to C_AVO) <= av(0 to C_AVO - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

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
    -- [E] LINE ENGINE.  Row 0 in the zone, then a run at every line start for the row after the one being shown.
    -- Slots of 16 clocks: both CORDICs work on sample j (c0 load, c1..c8 full iterations, c9 the radius and
    -- y << 8, c10..c15 y-only iterations), while sample j - 1 is normalised, looked up and written.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        type t_atn is array (0 to 15) of integer;
        constant C_ATN : t_atn := (8192, 4836, 2555, 1297, 651, 326, 163, 81, 41, 20, 10, 5, 3, 1, 0, 0);
        variable v_n  : unsigned(3 downto 0);
        variable v_x, v_y, v_ys : signed(17 downto 0);
        variable v_za : unsigned(15 downto 0);
        variable v_fx, v_fy : signed(17 downto 0);
        variable v_dx, v_dy : signed(14 downto 0);
        variable v_kick : boolean;
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 70 then
                e_vy <= resize(s_ys(11 downto 1), 20);
                e_wb <= '0';
            end if;
            v_kick := (s_zone = '1' and s_zc = 80) or (g_start = '1' and s_zone = '0');
            if v_kick then
                e_run <= '1'; e_c <= (others => '0'); e_j <= (others => '0');
                e_x <= c_x0;
                e_y <= signed(resize(e_vy(19 downto 6), 14)) - 2160;
                e_vy <= e_vy + s_ys;
            elsif e_run = '1' then
                e_c <= e_c + 1;
                if e_c = 15 then
                    e_j <= e_j + 1;
                    e_x <= e_x + signed(resize(c_xst, 14));
                    if e_j = c_n + 1 then
                        e_run <= '0'; e_wb <= not e_wb;
                    end if;
                end if;
            end if;

            -- CORDIC step decode, one clock ahead: c0 load, c1..c8 full iterations i = 0..7, c9..c14 y-only
            -- iterations i = 8..13, c15 hold.  Y = 2^i y: Y <- 2 (Y -+ x), x <- x +- (Y >> 2i), z <- z +- atan 2^-i
            v_n := e_c + 1;
            cq_ld <= '0'; cq_x <= '0'; cq_y <= '0';
            if e_run = '1' then
                if v_n = 0 then cq_ld <= '1';
                elsif v_n <= 8 then cq_x <= '1'; cq_y <= '1';
                elsif v_n <= 14 then cq_y <= '1'; end if;
            end if;
            if v_kick then cq_ld <= '1'; end if;
            cq_sh <= resize(v_n - 1, 3);
            cq_ai <= v_n - 1;

            -- inputs: facet (X, Y) x 4 (Q.4); lamp (L - P) or L, x 2 (Q.3)
            v_fx := shift_left(resize(e_x, 18), 2);
            v_fy := shift_left(resize(e_y, 18), 2);
            if s_far = '1' then
                v_dx := resize(c_lx, 15); v_dy := resize(c_ly, 15);
            else
                v_dx := resize(c_lx, 15) - resize(e_x, 15); v_dy := resize(c_ly, 15) - resize(e_y, 15);
            end if;

            -- lamp CORDIC (vectoring; the left half pre-rotated by a half turn)
            v_x := cl_x; v_y := cl_y;
            v_ys := shift_right(v_y, 2 * to_integer(cq_sh));
            if cq_x = '1' then
                if v_y(17) = '0' then cl_x <= v_x + v_ys; else cl_x <= v_x - v_ys; end if;
            elsif cq_ld = '1' then
                cl_x <= shift_left(resize(v_dx, 18), 1) xor (17 downto 0 => v_dx(14));
            end if;
            if cq_y = '1' then
                if v_y(17) = '0' then cl_y <= shift_left(v_y - v_x, 1); else cl_y <= shift_left(v_y + v_x, 1); end if;
            elsif cq_ld = '1' then
                cl_y <= shift_left(resize(v_dy, 18), 1) xor (17 downto 0 => v_dx(14));
            end if;
            if v_y(17) = '0' then v_za := to_unsigned(C_ATN(to_integer(cq_ai)), 16);
            else v_za := to_unsigned((65536 - C_ATN(to_integer(cq_ai))) mod 65536, 16); end if;
            if cq_y = '1' then cl_z <= cl_z + v_za;
            elsif cq_ld = '1' then
                if v_dx(14) = '1' then cl_z <= to_unsigned(32768, 16); else cl_z <= (others => '0'); end if;
            end if;
            -- facet CORDIC
            v_x := cf_x; v_y := cf_y;
            v_ys := shift_right(v_y, 2 * to_integer(cq_sh));
            if cq_x = '1' then
                if v_y(17) = '0' then cf_x <= v_x + v_ys; else cf_x <= v_x - v_ys; end if;
            elsif cq_ld = '1' then
                cf_x <= v_fx xor (17 downto 0 => v_fx(17));
            end if;
            if cq_y = '1' then
                if v_y(17) = '0' then cf_y <= shift_left(v_y - v_x, 1); else cf_y <= shift_left(v_y + v_x, 1); end if;
            elsif cq_ld = '1' then
                cf_y <= v_fy xor (17 downto 0 => v_fx(17));
            end if;
            if v_y(17) = '0' then v_za := to_unsigned(C_ATN(to_integer(cq_ai)), 16);
            else v_za := to_unsigned((65536 - C_ATN(to_integer(cq_ai))) mod 65536, 16); end if;
            if cq_y = '1' then cf_z <= cf_z + v_za;
            elsif cq_ld = '1' then
                if v_fx(17) = '1' then cf_z <= to_unsigned(32768, 16); else cf_z <= (others => '0'); end if;
            end if;

            -- the previous sample: capture (c0), normalise the lamp radius (c1..c5), G table (c6..c9),
            -- log A (c10), write (c11)
            if e_c = 0 then
                -- the radii are in x (unchanged since the 8th iteration); ring = K r >> 4 (CD: x 15/32)
                o_th <= cf_z(15 downto 2); o_ps <= cl_z(15 downto 2);
                if c_pat = 4 then o_rr <= unsigned(cf_x(16 downto 5)) - unsigned(cf_x(16 downto 9));
                else o_rr <= unsigned(cf_x(15 downto 4)); end if;
                if s_far = '1' or cl_x(17 downto 9) /= "000000000" then o_ro <= (others => '1');
                else o_ro <= unsigned(cl_x(8 downto 3)); end if;
                if cl_x(17 downto 15) /= "000" then n_sh <= (others => '1');
                else n_sh <= unsigned(cl_x(14 downto 0)); end if;
                n_cnt <= (others => '0');
            elsif e_c <= 5 then
                if n_sh(14) = '0' then n_sh <= shift_left(n_sh, 1); n_cnt <= n_cnt + 1; end if;
            end if;
            if s_zone = '1' and s_zc = 50 then
                g_ra <= to_unsigned(768, 10) + resize(s_gp(12 downto 5), 10);    -- the sequencer's log T
            elsif e_c = 6 then
                o_tiny <= not n_sh(14);
                g_ra <= (to_unsigned(5, 3) - n_cnt) & n_sh(13 downto 7);
            end if;
            g_f <= g_q;
            if s_zone = '1' and s_zc = 53 then z_lt <= unsigned(g_f(9 downto 0)); end if;
            if e_c = 10 then
                if s_far = '1' then o_la <= c_laf;
                elsif o_tiny = '1' then o_la <= to_signed(-2048, 12);
                else o_la <= c_ld - signed(g_f); end if;
            end if;
            sr_we <= '0';
            if e_c = 11 and e_run = '1' and e_j /= 0 then
                sr_we <= '1';
                sr_wa <= e_wb & (e_j - 1);
            end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- [S] Source: Osc (2-D triangle lattice, drifting) or camera luma ((Y >> 2) - 16), averaged over 8-pixel
    -- cells and scaled by K6 (a serial multiply, one per cell), each cell slewed down the screen (one pole, 1/8
    -- per line; the state lives in the cell store), then slewed across by two one-pole filters (1/8 per pixel),
    -- then cut into four levels at 0.34 / 0.50 / 0.66 of white (with the K6 offset toward 0.2)
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(13 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_h : unsigned(12 downto 0);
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
            -- 2: sum eight; at the eighth, take the cell's state (read a cell ahead) and start the gain multiply
            if s_lav = '0' then
                s_cur <= unsigned(s_lb_q(11 downto 0));
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
            end if;
            if s_lav = '1' and s_lc = 7 then
                s_ma <= shift_left(resize(s_acc + s_lin, 12), 1);
                s_mb <= c_gc;
                s_mp <= (others => '0');
                s_mk <= to_unsigned(8, 4);
                s_old <= s_cur;
                s_cur <= unsigned(s_lb_q(11 downto 0));
                s_fcell <= s_lcell;
            elsif s_mk /= 0 then
                -- 3: eight steps, acc = (acc + bit x 2 sum) / 2: (sum8 x gain) / 128
                if s_mb(0) = '1' then s_mp <= shift_right(s_mp + s_ma, 1); else s_mp <= shift_right(s_mp, 1); end if;
                s_mb <= shift_right(s_mb, 1);
                s_mk <= s_mk - 1;
            end if;
            -- the last step (it can coincide with the next cell's start): keep the product, state and cell
            s_wf <= '0';
            if s_mk = 1 then
                if s_mb(0) = '1' then s_pfin <= shift_right(s_mp + s_ma, 1); else s_pfin <= shift_right(s_mp, 1); end if;
                s_old2 <= s_old; s_fcell2 <= s_fcell;
                s_wf <= '1';
            end if;
            -- 4: state += (scaled - state) / 8
            s_wf2 <= s_wf;
            if s_wf = '1' then
                v_d := signed(resize(s_pfin, 14)) - signed(resize(s_old2, 14));
                v_d := signed(resize(s_old2, 14)) + shift_right(v_d, 3);
                if v_d < 0 then s_new <= (others => '0');
                elsif v_d > 4095 then s_new <= (others => '1');
                else s_new <= unsigned(v_d(11 downto 0)); end if;
                s_wcell <= s_fcell2;
            end if;
            -- 5: write
            s_lb_we <= s_wf2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);

            -- pixel side: the cell stream (the line above's state), two slews across, the level comparators
            s_lv <= unsigned(s_lb_q(11 downto 0));
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 3);
            s_h1 <= unsigned(v_e(15 downto 0));
            v_e  := signed(resize(s_h1, 17)) - signed(resize(s_h2, 17));
            v_e  := signed(resize(s_h2, 17)) + shift_right(v_e, 3);
            s_h2 <= unsigned(v_e(15 downto 0));
            v_h := resize(shift_right(s_h2, 4), 13) + resize(c_off, 13);
            s_hs <= v_h;
            if s_hs > 2310 then s_lev <= "11";
            elsif s_hs > 1750 then s_lev <= "10";
            elsif s_hs > 1190 then s_lev <= "01";
            else s_lev <= "00"; end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_d14 : unsigned(13 downto 0);
        variable v_16  : unsigned(15 downto 0);
        variable v_ph  : unsigned(12 downto 0);
        variable v_a, v_b, v_ta, v_tb : unsigned(9 downto 0);
        variable v_t   : unsigned(9 downto 0);
        variable v_q4  : unsigned(2 downto 0);
        variable v_left : std_logic;
        variable v_phi : unsigned(13 downto 0);
        variable v_tag : unsigned(3 downto 0);
        variable v_e   : std_logic;
        variable v_cy, v_cu, v_cv : unsigned(9 downto 0);
        variable v_r   : signed(13 downto 0);
        variable v_u2  : std_logic;
        variable v_hi  : std_logic;
        variable v_c2  : unsigned(5 downto 0);
        variable v_k   : unsigned(3 downto 0);
        variable v_k48 : unsigned(5 downto 0);
        variable v_ix  : signed(12 downto 0);
        variable v_dsh : unsigned(2 downto 0);
        variable v_cp, v_cm : unsigned(5 downto 0);
        variable v_n4  : unsigned(3 downto 0);
        variable v_ty  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- display bank (toggles at each line start, row 0 = bank 0)
            if s_zone = '1' then d_bank <= '1'; elsif g_start = '1' then d_bank <= not d_bank; end if;

            -- sample reads: sample 0 at the line start, sample j + 1 when the counter reaches 16 (j + 1), so each
            -- segment loads at the clock its first pixel reaches stage 20
            if g_start = '1' then
                r_c <= (others => '0'); r_run <= '1';
            elsif r_run = '1' then
                r_c <= r_c + 1;
                if r_c = resize(c_n & "0000", 12) then r_run <= '0'; end if;
            end if;
            r_sr(1) <= '0';
            if g_start = '1' then
                r_sr(1) <= '1';
                sr_ra <= (not d_bank) & "0000000";
            elsif r_run = '1' and r_c(3 downto 0) = 0 and r_c /= 0 then
                r_sr(1) <= '1';
                sr_ra <= d_bank & r_c(10 downto 4);
            end if;
            r_sr(3 downto 2) <= r_sr(2 downto 1);
            sr_f <= sr_q;
            -- interpolators: at each sample's arrival load the segment that ends at it (value = the previous sample,
            -- slope = the difference / 16); else step.  Output = stage 20.
            if r_sr(3) = '1' then
                if r_one = '0' then
                    r_one <= '1';
                else
                    i_th <= s_pth & "0000"; i_dth <= signed(unsigned(sr_f(63 downto 50)) - s_pth);
                    i_ps <= s_pps & "0000"; i_dps <= signed(unsigned(sr_f(49 downto 36)) - s_pps);
                    i_la <= s_pla & "0000";
                    i_dla <= resize(signed(sr_f(35 downto 24)), 13) - resize(s_pla, 13);
                    i_rr <= s_prr & "0000";
                    i_drr <= signed(resize(unsigned(sr_f(23 downto 12)), 13)) - signed(resize(s_prr, 13));
                    i_ro <= s_pro & "0000";
                    i_dro <= signed(resize(unsigned(sr_f(11 downto 6)), 7)) - signed(resize(s_pro, 7));
                end if;
                s_pth <= unsigned(sr_f(63 downto 50)); s_pps <= unsigned(sr_f(49 downto 36));
                s_pla <= signed(sr_f(35 downto 24)); s_prr <= unsigned(sr_f(23 downto 12));
                s_pro <= unsigned(sr_f(11 downto 6));
            else
                i_th <= i_th + unsigned(resize(i_dth, 18));
                i_ps <= i_ps + unsigned(resize(i_dps, 18));
                i_la <= i_la + resize(i_dla, 16);
                i_rr <= i_rr + unsigned(resize(i_drr, 16));
                i_ro <= i_ro + unsigned(resize(i_dro, 10));
            end if;
            if g_start = '1' then r_one <= '0'; end if;

            -- lattices (values for the pixel at stage 20): phase A (Q.2, wraps at the x pitch, counts cells),
            -- phase B (diamonds' second lattice)
            if av(19) = '1' and av(20) = '0' then
                la_ph <= resize(la_s(17 downto 8), 12);
                la_c <= la_sc; lb_ph <= resize(lb_s(17 downto 8), 12); lb_c <= lb_sc;
            else
                v_ph := resize(la_ph, 13) + resize(l_dx, 13);
                if v_ph >= resize(l_pw, 13) then la_ph <= resize(v_ph - resize(l_pw, 13), 12); la_c <= la_c + 1;
                else la_ph <= v_ph(11 downto 0); end if;
                v_ph := resize(lb_ph, 13) + resize(l_dx, 13);
                if v_ph >= resize(l_pw, 13) then lb_ph <= resize(v_ph - resize(l_pw, 13), 12); lb_c <= lb_c + 1;
                else lb_ph <= v_ph(11 downto 0); end if;
            end if;

            -- 21: per-pattern intermediates
            p21_th <= i_th(17 downto 4);
            v_d14 := i_th(17 downto 4) + 8192;
            if i_rr(12) = '1' then v_d14 := v_d14 + 512; end if;
            v_k := v_d14(13 downto 10);
            p21_k <= v_k;
            p21_rg <= i_rr(15 downto 12);
            p21_pw <= f_pwc(i_rr(12), f_m3add(f_m3(v_k), f_m3(i_rr(15 downto 12))));
            v_d14 := i_th(17 downto 4) + 8192;
            v_16 := resize(v_d14, 16) + shift_left(resize(v_d14, 16), 1);
            v_k48 := v_16(15 downto 10);
            p21_k48 <= v_k48;
            v_dsh := (la_c(2 downto 0) + lb_c(3 downto 1)) xor (lb_c(1 downto 0) & la_c(3));
            p21_dph <= f_dph(la_c(0) xor lb_c(0), v_dsh);
            p21_q <= resize(shift_right(resize(f_tri7(la_c(4 downto 0) & "000"), 8)
                                        + resize(f_tri7(ly_c(4 downto 0) & "000"), 8), 4), 4);
            -- scales: own offset |la - 320|, lower offset (la or 640 - la), x tan 22.5, the lower scale's cover
            if la_ph >= 320 then v_hi := '1'; v_a := resize(la_ph - 320, 10); v_b := resize(640 - la_ph, 10);
            else v_hi := '0'; v_a := resize(320 - la_ph, 10); v_b := resize(la_ph, 10); end if;
            p21_oa <= v_a; p21_ol <= v_b; p21_hi <= v_hi;
            p21_toa <= shift_right(v_a, 2) + shift_right(v_a, 3) + shift_right(v_a, 5);
            p21_tol <= shift_right(v_b, 2) + shift_right(v_b, 3) + shift_right(v_b, 5);
            -- v_b < hw, straight from la_ph: la_ph > 640 - hw on the right half, la_ph < hw on the left
            if v_hi = '1' then
                if la_ph > resize(r_thw, 12) then v_u2 := '1'; else v_u2 := '0'; end if;
            else
                if la_ph < resize(r_hw, 12) then v_u2 := '1'; else v_u2 := '0'; end if;
            end if;
            p21_u2 <= v_u2;
            v_cp := la_c(5 downto 0) + 1; v_cm := la_c(5 downto 0) - 1;
            if v_u2 = '1' and v_hi = '1' and ly_c(0) = '0' then v_c2 := v_cp;
            elsif v_u2 = '1' and v_hi = '0' and ly_c(0) = '1' then v_c2 := v_cm;
            else v_c2 := la_c(5 downto 0); end if;
            -- stars: the two thin diamonds (|ox| + 4 |oy| < 360, 4 |ox| + |oy| < 360) and |ox| > |oy|, ox = la_ph - 432,
            -- as compares of la_ph with the row's thresholds
            if la_ph >= 432 then p21_sxp <= '1'; else p21_sxp <= '0'; end if;
            if la_ph > r_sal and la_ph < resize(r_sah, 12) then p21_sa <= '1'; else p21_sa <= '0'; end if;
            if la_ph >= resize(r_sbl, 12) and la_ph <= resize(r_sbh, 12) then p21_sb <= '1'; else p21_sb <= '0'; end if;
            if la_ph > resize(r_sch, 12) or la_ph < resize(r_scl, 12) then p21_sh <= '1'; else p21_sh <= '0'; end if;
            p21_c0 <= la_c(0) & lb_c(0) & ly_c(0);
            p21_lev <= s_lev;
            -- the shade hash's inputs
            case to_integer(c_pat) is
                when 0      => p21_ha <= resize(v_k, 6); p21_hb <= resize(i_rr(15 downto 12), 6);
                when 1      => p21_ha <= v_k48; p21_hb <= "001101";
                when 2      => p21_ha <= la_c(5 downto 0); p21_hb <= lb_c(5 downto 0);
                when 3      =>
                    p21_ha <= v_c2;
                    if v_u2 = '1' then p21_hb <= ly_c(5 downto 0) + 1; else p21_hb <= ly_c(5 downto 0); end if;
                when 4      => p21_ha <= resize(i_rr(15 downto 12), 6); p21_hb <= "000111";
                when 5 | 6  => p21_ha <= la_c(5 downto 0); p21_hb <= ly_c(5 downto 0);
                when others => p21_ha <= "000000"; p21_hb <= "000000";
            end case;
            pps(21) <= i_ps(17 downto 4); pla(21) <= i_la(15 downto 4); pro(21) <= i_ro(9 downto 4);

            -- 22: groove angle (14-bit turns), facet tag, shade
            v_tag := "0000"; v_phi := (others => '0');
            case to_integer(c_pat) is
                when 0 =>   -- pinwheel: 16 sectors to a ring, alternate rings offset half a sector
                    v_phi := (p21_k + p21_pw(13 downto 10)) & p21_pw(9 downto 0);
                    v_tag := "00" & p21_k(0) & p21_rg(0);
                when 1 =>   -- sunburst: 48 wedges, radial and tangential grooves
                    if p21_k48(0) = '1' then v_phi := p21_th + 4096; else v_phi := p21_th; end if;
                    v_tag := "000" & p21_k48(0);
                when 2 =>   -- diamonds: two lattices, two groove directions, each nudged by its hash
                    v_phi := p21_dph;
                    v_tag := "00" & p21_c0(2) & p21_c0(1);
                when 3 =>   -- fish scales: each a fan of 8 sectors under the scale of the row below
                    if p21_u2 = '1' then
                        v_a := p21_ol; v_b := r_o2l; v_ta := p21_tol; v_tb := r_t2l; v_left := p21_hi;
                    else
                        v_a := p21_oa; v_b := r_o2; v_ta := p21_toa; v_tb := r_t2; v_left := not p21_hi;
                    end if;
                    v_q4 := "000";
                    if v_b > v_ta then v_q4 := "001"; end if;
                    if v_b > v_a then v_q4 := "010"; end if;
                    if v_a < v_tb then v_q4 := "011"; end if;
                    if v_left = '0' then v_q4 := not v_q4; end if;
                    v_phi := '1' & v_q4 & "1000000000";      -- (q4 << 10) + 8704
                    v_tag := "00" & (p21_c0(0) xor p21_u2) & (p21_c0(2) xor (p21_u2 and (p21_hi xor p21_c0(0))));
                when 4 =>   -- CD: one set of circular grooves
                    v_phi := p21_th;
                    v_tag := "000" & p21_rg(0);
                when 5 =>   -- dot matrix: 30 px dots, 16 groove angles in a slow swirl
                    v_phi := shift_left(resize(p21_q, 14), 9);
                    v_tag := "00" & p21_c0(2) & p21_c0(0);
                when 6 =>   -- stars: four points, each split in two bevels with their own grooves
                    if p21_sa = '1' or p21_sb = '1' then
                        if p21_sh = '1' then
                            v_phi := f_star('0' & (not p21_sxp) & r_oyn);
                            v_tag := "10" & (not p21_sxp) & r_oyn;
                        else
                            v_phi := f_star('1' & r_oyn & (not p21_sxp));
                            v_tag := "11" & r_oyn & (not p21_sxp);
                        end if;
                    else
                        v_phi := to_unsigned(782, 14);
                        v_tag := "0000";
                    end if;
                when others =>   -- brushed: one direction, a faint jitter every two lines
                    v_phi := to_unsigned(782, 14) + resize(r_bj & "0000", 14);
                    v_tag := "0000";
            end case;
            -- the camera's lighter levels: smooth plates turned 22.5 deg a level
            if p21_lev /= "00" then
                v_phi := to_unsigned(652, 14) + shift_left(resize(p21_lev, 14), 10);
                v_tag := "01" & p21_lev;
            end if;
            p22_phi <= v_phi; p22_tag <= v_tag;
            if p21_lev /= "00" then p22_sh <= '1' & p21_lev; else p22_sh <= f_hash(p21_ha, p21_hb); end if;
            pps(22) <= pps(21); pla(22) <= pla(21); pro(22) <= pro(21);

            -- 23: phi - psi folded to a quarter turn -> the -log|cos| address
            v_d14 := p22_phi - pps(22);
            if v_d14(12) = '1' then v_d14 := resize(8192 - resize(v_d14(12 downto 0), 14), 14);
            else v_d14 := resize(v_d14(12 downto 0), 14); end if;
            if v_d14(12) = '1' then p23_ca <= (others => '1'); else p23_ca <= v_d14(11 downto 2); end if;
            ptag(23) <= p22_tag; psh(23) <= p22_sh;
            for k in 24 to 30 loop ptag(k) <= ptag(k - 1); end loop;
            for k in 24 to 29 loop psh(k) <= psh(k - 1); end loop;
            for k in 23 to 25 loop pla(k) <= pla(k - 1); end loop;
            for k in 23 to 32 loop pro(k) <= pro(k - 1); end loop;
            -- 24: ROM; 25: fabric copy
            lc_f <= lc_q;
            -- 26: log lambda_1 = log A - (-log|cos|)
            p26_ix <= resize(pla(25), 13) - signed(resize(unsigned(lc_f), 13));
            -- 27: the code ROM's address; outside it = no order visible
            code_a <= unsigned(p26_ix(9 downto 0));
            if p26_ix(12 downto 10) /= "000" then p27_hi <= '1'; else p27_hi <= '0'; end if;
            -- 28: ROM; 29: fabric copy
            p28_hi <= p27_hi; p29_hi <= p28_hi;
            code_f <= code_q;
            -- 30: the visible code (First: order 1 only); palette address (silver shade where none)
            if p29_hi = '1' or unsigned(code_f) = 0 or (s_all = '0' and unsigned(code_f) > 14) then
                p30_code <= (others => '0');
                pal_a <= s_gold & "1000" & psh(29);
            else
                p30_code <= unsigned(code_f);
                pal_a <= s_gold & '0' & unsigned(code_f);
            end if;
            -- 31: palette ROM; 32: fabric copy
            pal_f <= pal_q;

            -- keyer: line store {tag, code bit 0, e, e above, st} of the row above, read for stage 30
            if av(27) = '1' then k_x27 <= k_x27 + 1; else k_x27 <= (others => '0'); end if;
            ls_ra <= k_x27;
            ls_f <= ls_q;
            if s_zone = '1' then k_top <= '1'; elsif av(32) = '1' and av(31) = '0' then k_top <= '0'; end if;
            -- 31: e = the tag differs from the left or from above; st = the code does
            v_e := '0';
            if ptag(30) /= k31_tag and av(31) = '1' then v_e := '1'; end if;
            if k_top = '0' and ptag(30) /= unsigned(ls_f(7 downto 4)) then v_e := '1'; end if;
            k31_e <= v_e and av(30);
            v_e := '0';
            if p30_code(0) /= k31_c1 and av(31) = '1' then v_e := '1'; end if;
            if k_top = '0' and p30_code(0) /= ls_f(3) then v_e := '1'; end if;
            k31_st <= v_e and av(30);
            k31_tag <= ptag(30); k31_c1 <= p30_code(0);
            if k_top = '1' or av(30) = '0' then k31_ea <= '0'; k31_ea2 <= '0'; k31_sta <= '0';
            else k31_ea <= ls_f(2); k31_ea2 <= ls_f(1); k31_sta <= ls_f(0); end if;
            -- 32: write {tag, code bit 0, e, e above, st}; the window shift registers
            if av(31) = '1' then k_x31 <= k_x31 + 1; else k_x31 <= (others => '0'); end if;
            ls_we <= av(31);
            ls_wa <= k_x31;
            ls_wd <= std_logic_vector(k31_tag) & k31_c1 & k31_e & k31_ea & k31_st;
            k_e0 <= k_e0(1 downto 0) & k31_e;     -- row y (this row)
            k_e1 <= k_e1(1 downto 0) & k31_ea;    -- row y - 1
            k_e2 <= k_e2(1 downto 0) & k31_ea2;   -- row y - 2
            k_s0 <= k_s0(1 downto 0) & k31_st;
            k_s1 <= k_s1(1 downto 0) & k31_sta;
            -- 33: counts over the window (the middle row = y - 1); the lip: the window centre is not an edge and its
            -- neighbour in the same row, one step toward the lamp, is (it follows every non-horizontal edge on the
            -- lamp side and never forms a single-row run)
            v_n4 := resize(f_pc3(k_e0), 4) + resize(f_pc3(k_e1), 4) + resize(f_pc3(k_e2), 4);
            if v_n4 > 4 then k33_ne <= "100"; else k33_ne <= v_n4(2 downto 0); end if;
            v_n4 := resize(f_pc3(k_s0), 4) + resize(f_pc3(k_s1), 4);
            if v_n4 > 4 then k33_ns <= "100"; else k33_ns <= v_n4(2 downto 0); end if;
            if c_sx = '1' then v_e := k_e1(2); else v_e := k_e1(0); end if;
            k33_lip <= v_e and not k_e1(1) and s_emb;
            pcol(33) <= pal_f(31 downto 2);
            -- the glint (Near): smoothstep(35 px, 0) of the lamp distance, in sixteenths
            if pro(32) >= 58 then p33_gl <= (others => '0');
            else
                case to_integer(pro(32)(5 downto 2)) is
                    when 0      => p33_gl <= to_unsigned(16, 5);
                    when 1 | 2  => p33_gl <= to_unsigned(15, 5);
                    when 3      => p33_gl <= to_unsigned(14, 5);
                    when 4      => p33_gl <= to_unsigned(12, 5);
                    when 5      => p33_gl <= to_unsigned(11, 5);
                    when 6      => p33_gl <= to_unsigned(9, 5);
                    when 7      => p33_gl <= to_unsigned(8, 5);
                    when 8      => p33_gl <= to_unsigned(6, 5);
                    when 9      => p33_gl <= to_unsigned(4, 5);
                    when 10     => p33_gl <= to_unsigned(3, 5);
                    when 11     => p33_gl <= to_unsigned(2, 5);
                    when 12     => p33_gl <= to_unsigned(1, 5);
                    when others => p33_gl <= to_unsigned(0, 5);
                end case;
            end if;

            -- 34: one blend: the lip (light), else the facet keyline (dark, Embossed), else the step lines, else
            -- the glint (white)
            pcol(34) <= pcol(33);
            if k33_lip = '1' then
                p34_kc <= "01";
                p34_k <= to_unsigned(7, 5);
                v_ty := to_unsigned(C_HF_LIP_Y, 10); p34_tu <= to_unsigned(C_HF_LIP_U, 10); p34_tv <= to_unsigned(C_HF_LIP_V, 10);
            elsif s_emb = '1' and k33_ne /= 0 then
                case to_integer(k33_ne) is
                    when 1      => p34_k <= to_unsigned(5, 5);  p34_kc <= "01";
                    when 2      => p34_k <= to_unsigned(9, 5);  p34_kc <= "01";
                    when 3      => p34_k <= to_unsigned(14, 5); p34_kc <= "10";
                    when others => p34_k <= to_unsigned(16, 5); p34_kc <= "10";
                end case;
                v_ty := to_unsigned(C_HF_KEY_Y, 10); p34_tu <= to_unsigned(C_HF_KEY_U, 10); p34_tv <= to_unsigned(C_HF_KEY_V, 10);
            elsif k33_ns /= 0 then
                case to_integer(k33_ns) is
                    when 1      => p34_k <= to_unsigned(2, 5); p34_kc <= "00";
                    when 2      => p34_k <= to_unsigned(4, 5); p34_kc <= "01";
                    when 3      => p34_k <= to_unsigned(6, 5); p34_kc <= "01";
                    when others => p34_k <= to_unsigned(8, 5); p34_kc <= "01";
                end case;
                v_ty := to_unsigned(C_HF_KEY_Y, 10); p34_tu <= to_unsigned(C_HF_KEY_U, 10); p34_tv <= to_unsigned(C_HF_KEY_V, 10);
            else
                p34_k <= p33_gl;
                if p33_gl >= 12 then p34_kc <= "10"; elsif p33_gl >= 4 then p34_kc <= "01"; else p34_kc <= "00"; end if;
                v_ty := to_unsigned(C_HF_GLW_Y, 10); p34_tu <= to_unsigned(C_HF_GLW_U, 10); p34_tv <= to_unsigned(C_HF_GLW_V, 10);
            end if;
            v_cy := unsigned(pcol(33)(29 downto 20));
            p34_dy <= signed(resize(v_ty, 11)) - signed(resize(v_cy, 11));
            -- 35: luma (target - base) x k in two halves; chroma: base, the mean of base and target, or the target
            pcol(35) <= pcol(34);
            v_cy := unsigned(pcol(34)(29 downto 20)); v_cu := unsigned(pcol(34)(19 downto 10)); v_cv := unsigned(pcol(34)(9 downto 0));
            p35_sy <= resize(p34_dy * signed('0' & p34_k(1 downto 0)), 13);
            p35_ty <= resize(p34_dy * signed('0' & p34_k(4 downto 2)), 13);
            case p34_kc is
                when "10"   => p35_u <= p34_tu; p35_v <= p34_tv;
                when "01"   => p35_u <= resize(shift_right(resize(v_cu, 11) + p34_tu, 1), 10);
                               p35_v <= resize(shift_right(resize(v_cv, 11) + p34_tv, 1), 10);
                when others => p35_u <= v_cu; p35_v <= v_cv;
            end case;
            -- 36: base + (target - base) k / 16; black outside the generated avid
            v_cy := unsigned(pcol(35)(29 downto 20));
            v_r := resize(p35_sy, 14) + shift_left(resize(p35_ty, 14), 2);
            if av(35) = '0' then s_y36 <= to_unsigned(64, 10);
            else v_r := signed(resize(v_cy, 14)) + shift_right(v_r, 4); s_y36 <= unsigned(v_r(9 downto 0)); end if;
            if av(35) = '0' then s_u36 <= to_unsigned(512, 10); s_v36 <= to_unsigned(512, 10);
            else s_u36 <= p35_u; s_v36 <= p35_v; end if;
            s_bah <= s_bah(6 downto 0) & av(35);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [P] lattice rows: per-pattern pitches; the start phases and per-row constants for the next row at each
    -- line end (row 0 in the zone)
    ---------------------------------------------------------------------------
    p_lat : process(clk)
        variable v_y   : unsigned(16 downto 0);
        variable v_s   : unsigned(18 downto 0);
        variable v_wrap : boolean;
        variable v_q2  : unsigned(11 downto 0);
        variable v_lyq : unsigned(9 downto 0);
        variable v_o   : signed(10 downto 0);
        variable v_ly  : unsigned(15 downto 0);
        variable v_lc  : unsigned(7 downto 0);
        variable v_t   : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            case to_integer(c_pat) is
                when 2      => l_pw <= to_unsigned(600, 12);  l_py <= to_unsigned(65535, 16);   -- diamonds 150
                when 3      => l_pw <= to_unsigned(640, 12);  l_py <= to_unsigned(20480, 16);   -- scales 160 x 80
                when 5      => l_pw <= to_unsigned(120, 12);  l_py <= to_unsigned(7680, 16);    -- dots 30
                when others => l_pw <= to_unsigned(864, 12);  l_py <= to_unsigned(55296, 16);   -- stars 216
            end case;
            l_dx <= resize(shift_left(resize(s_xs, 4), 1), 4);
            l_dk <= f_ldk(s_tid);
            -- the first pixel's virtual x (Q.2, mod the pitch) and the cell it falls in
            if s_xs = 4 then
                case to_integer(c_pat) is
                    when 2      => l_q0 <= to_unsigned(364, 10); l_c0 <= '1';
                    when 3      => l_q0 <= to_unsigned(324, 10); l_c0 <= '1';
                    when 5      => l_q0 <= to_unsigned(4, 10);   l_c0 <= '0';
                    when others => l_q0 <= to_unsigned(100, 10); l_c0 <= '1';
                end case;
            elsif s_xs = 3 then
                l_q0 <= to_unsigned(3, 10); l_c0 <= '0';
            else
                l_q0 <= to_unsigned(2, 10); l_c0 <= '0';
            end if;

            v_ly := ly_ph; v_lc := ly_c;
            if s_zone = '1' then
                v_ly := resize(shift_right(s_ys, 1), 16); v_lc := (others => '0');
                ly_ph <= v_ly; ly_c <= v_lc; l_row <= (others => '0');
                la_s <= resize(l_q0 & x"00", 18) + resize(shift_right(l_dk, 1), 18); la_sc <= "0000000" & l_c0;
                lb_s <= resize(l_q0 & x"00", 18) - resize(shift_right(l_dk, 1), 18); lb_sc <= to_unsigned(128, 8);
            elsif av(20) = '1' and av(19) = '0' then
                -- the next row
                l_row <= l_row + 1;
                v_y := resize(ly_ph, 17) + resize(s_ys, 17);
                v_wrap := v_y >= resize(l_py, 17);
                if v_wrap then v_ly := resize(v_y - resize(l_py, 17), 16); v_lc := ly_c + 1;
                else v_ly := v_y(15 downto 0); end if;
                ly_ph <= v_ly; ly_c <= v_lc;
                if c_pat = 2 then
                    -- diamonds: u start + shift, v start - shift (mod the pitch)
                    v_s := resize(la_s, 19) + resize(l_dk, 19);
                    if v_s >= 153600 then la_s <= resize(v_s - 153600, 18); la_sc <= la_sc + 1; else la_s <= v_s(17 downto 0); end if;
                    if lb_s >= resize(l_dk, 18) then lb_s <= lb_s - resize(l_dk, 18);
                    else lb_s <= lb_s + 153600 - resize(l_dk, 18); lb_sc <= lb_sc - 1; end if;
                elsif v_wrap then
                    -- scales / stars: alternate rows offset by half the x pitch
                    if ly_c(0) = '0' then v_q2 := resize(l_q0, 12) + shift_right(l_pw, 1);    -- the new row is odd
                    else v_q2 := resize(l_q0, 12); end if;
                    if v_q2 >= l_pw then la_s <= resize((v_q2 - l_pw) & x"00", 18); la_sc <= ("0000000" & l_c0) + 1;
                    else la_s <= resize(v_q2 & x"00", 18); la_sc <= "0000000" & l_c0; end if;
                end if;
            end if;
            -- per-row constants from the row's phase (computed every clock; read during the row)
            v_lyq := resize(shift_right(ly_ph, 6), 10);            -- the row's y within the band, Q.2
            r_o2  <= 320 - v_lyq;
            r_o2l <= 640 - v_lyq;
            r_t2  <= shift_right(r_o2, 2) + shift_right(r_o2, 3) + shift_right(r_o2, 5);
            r_t2l <= shift_right(r_o2l, 2) + shift_right(r_o2l, 3) + shift_right(r_o2l, 5);
            r_hw  <= '0' & unsigned(sn_f(6 downto 0)) & '0';
            r_thw <= to_unsigned(640, 10) - resize(r_hw, 10);
            v_o := signed(resize(v_lyq, 11)) - 432;
            r_oy  <= unsigned(resize(abs(v_o), 12));
            r_oyn <= v_o(10);
            -- stars: la_ph thresholds from |oy| (|ox| + 4|oy| < 360 <=> 72 + 4|oy| < la_ph < 792 - 4|oy|, ...)
            r_sal <= shift_left(r_oy, 2) + 72;
            if r_oy < 198 then r_sah <= resize(to_unsigned(792, 12) - shift_left(r_oy, 2), 10);
            else r_sah <= (others => '0'); end if;
            if r_oy < 360 then
                v_t := resize(shift_right(to_unsigned(359, 12) - r_oy, 2), 10);
                r_sbl <= to_unsigned(432, 10) - v_t; r_sbh <= to_unsigned(432, 10) + v_t;
            else
                r_sbl <= to_unsigned(433, 10); r_sbh <= to_unsigned(432, 10);
            end if;
            r_sch <= resize(r_oy, 10) + 432;
            if r_oy < 432 then r_scl <= resize(to_unsigned(432, 12) - r_oy, 10); else r_scl <= (others => '0'); end if;
            r_bj  <= l_row(3 downto 1) xor l_row(6 downto 4) xor "101";
        end if;
    end process p_lat;

    ---------------------------------------------------------------------------
    -- [F] Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent
    -- 8-sums, resynced to neutral once 8 blank samples are in), luma [1 2 1]/4
    -- at the same centre, luma 13/16, the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            yd(1) <= s_y36;
            for k in 2 to 5 loop yd(k) <= yd(k - 1); end loop;
            -- 37: chroma sums ; luma [1 2 1]
            if s_bah = "00000000" then
                s_bau <= to_unsigned(1024, 11); s_bav <= to_unsigned(1024, 11);
            else
                s_bau <= s_bau + s_u36(9 downto 2) - unsigned(s_fa(15 downto 8));
                s_bav <= s_bav + s_v36(9 downto 2) - unsigned(s_fa(7 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_s := resize(yd(5), 12) + shift_left(resize(yd(4), 12), 1) + resize(yd(3), 12);
            s_y37 <= v_s(11 downto 2);
            -- 38: chroma out ; luma 13/16
            v_s := resize(s_bau, 12) + s_baud; s_u38 <= v_s(11 downto 2);
            v_s := resize(s_bav, 12) + s_bavd; s_v38 <= v_s(11 downto 2);
            if s_y37 > 64 then s_dl38 <= s_y37 - 64; else s_dl38 <= (others => '0'); end if;
            s_y38 <= s_y37;
            -- 39: luma 13/16
            s_y39 <= s_y38 - shift_right(s_dl38, 3) - shift_right(s_dl38, 4); s_u39 <= s_u38; s_v39 <= s_v38;
            -- 40: blanking gate, on the avid of the pixel the filters centre on (stage 44 in the avid count)
            if av(C_AVO - 1) = '1' then
                s_y40 <= s_y39; s_u40 <= s_u39; s_v40 <= s_v39;
            else
                s_y40 <= to_unsigned(64, 10); s_u40 <= to_unsigned(512, 10); s_v40 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y40);
    data_out.u       <= std_logic_vector(s_u40);
    data_out.v       <= std_logic_vector(s_v40);
    data_out.hsync_n <= sy_f(0);
    data_out.vsync_n <= sy_f(1);
    data_out.field_n <= sy_f(2);
    data_out.avid    <= av(C_AVO);

end architecture holofoil;
