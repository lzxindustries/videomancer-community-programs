-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Chromatrope v0.1.0 -- Patchbay: the Victorian magic-lantern slide of two painted glass discs that a crank turns
-- against each other; their paints mix like stacked gels and the crossings bloom outward or inward.
--
-- The patch:
--   polar module   : virtual-1080 coordinates about the screen centre -> one vectoring CORDIC at 1/16 of the pixel
--                    rate (zoetrope's unit) -> the angle and the radius M; per sample: R = M x 1/p (one serial
--                    multiplier per disc), log2 (M + 0.6 pA) by a serial normaliser + a correction ROM, the Twist
--                    term wind = W x (log2 (M + 0.6 pA) - log2 0.6 pA) (one serial multiplier), the disc angles
--                    theta - crank - turn + wind (A) and theta + crank - turn - 1.15 wind (B), the log-spiral phase
--                    2.75 (log2 (M + 0.6 pA) - log2 pA); five interpolators to the pixel rate (16-bit turns wrap);
--                    log2 0.6 pA is measured by the same log unit in the vblank (the radius forced to 0)
--   band shapers   : per disc n theta (n = 4, 6, 8, 12 per pattern: never a seam), a shape table (petal |sin|,
--                    wave sin, star f), the radial phase q = R + the camera push -> band = floor(q +- shape) (star:
--                    q x f), the alternate-sector trick, paint index = band mod k (k divides n on angular patterns)
--   leading        : class = {disc A band low bits, disc B band low bits, camera tone}; a {class, age} line buffer
--                    gives the vertical run, a class history the horizontal run; ink where
--                    1 / sqrt(1 / dh^2 + 1 / dv^2) < w (table): even black lines at any twist (cleave's keyer)
--   paint          : one block-RAM table (set, Gel / Glow, A paint, B paint) -> YUV: Gel = lamp x A x B per channel,
--                    Glow = 1 - exp(-1.25 x 0.62 (A + B)); black lines (Glow: the colour at 3/8); the crank's hub
--   camera         : luma (or S11's drifting triangle oscillators) averaged in 8-pixel cells, a one-pole down the
--                    screen (cell store), two one-poles across, x K6 gain -> push (adds to both discs' q) and three
--                    tone levels: dark = both discs, mid = disc A alone, light = clear warm glass (kikuchi's path)
--   lantern (S10)  : a round mask of 0.47 H with a soft fall-off 1 - 0.35 (r / R)^4
--   output         : zoetrope's conditioning (chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1], luma 13/16, blanking gate)
--
--   K1 Disc A, K2 Disc B, K3 Scale, K4 Paint, K5 Crank, K6 Camera, P12 TWIST
--   S7 Lines Fine / Bold, S8 Discs Pair / Single, S9 Light Gel / Glow, S10 Frame Full / Lantern,
--   S11 Source Video / Osc
-- Shell (heirloom/lozenge via patchbay/zoetrope): generated avid, one latency, output conditioning, virtual 1080.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.chromatrope_pkg.all;
use work.all;

architecture chromatrope of program_top is
    constant C_CO  : integer := 73;          -- the colour output (s_yc .. : stage C_CO)
    constant C_LAT : integer := C_CO + 3;    -- the output register is stage C_LAT + 1 (the filters' centre: C_LAT + 5)
    constant C_SO  : integer := C_LAT + 8;   -- the output syncs (s_sy(C_SO)), level with the filters' centre: the
                                             -- hsync latency = processing_delay_clks = 84
    constant C_D0  : integer := 49;          -- camera ring: the stream is data_in 51 clocks back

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

    -- 16-bit phase -> triangle, unsigned 8 bits (0 at 0, 255 at a half turn)
    function f_triu(p : unsigned(15 downto 0)) return unsigned is
    begin
        if p(15) = '0' then return p(14 downto 7); else return not p(14 downto 7); end if;
    end function;

    -- patterns: 0 spokes (8), 1 petals (6), 2 rings (8), 3 waves (6), 4 star (6), 5 chequer (12), 6 spiral (4),
    -- 7 log spiral (12).  n theta = (theta << (2 + nhi)) + (theta << nlo) (nlo "00" = none, "01" << 1, "10" << 2)
    function f_nhi(p : unsigned(2 downto 0)) return std_logic is
    begin
        case to_integer(p) is
            when 0 | 2 | 5 | 7 => return '1';
            when others        => return '0';
        end case;
    end function;
    function f_nlo(p : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(p) is
            when 1 | 3 | 4 => return "01";
            when 5 | 7     => return "10";
            when others    => return "00";
        end case;
    end function;
    -- shape table kind: 0 petal, 1 wave, 2 star
    function f_kind(p : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(p) is
            when 3      => return "01";
            when 4      => return "10";
            when others => return "00";
        end case;
    end function;
    -- band phase: 0 q, 1 q - shape (petal), 2 q +- shape (wave), 3 q x shape (star), 4 q + n theta (spirals)
    function f_vsel(p : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(p) is
            when 1      => return "001";
            when 3      => return "010";
            when 4      => return "011";
            when 6 | 7  => return "100";
            when others => return "000";
        end case;
    end function;
    -- band: 0 alternate sectors (2 b + sector parity), 1 chequer (b + sector), 2 spokes (sector), 3 plain (b)
    function f_bmode(p : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(p) is
            when 1 | 2 | 3 | 4 => return "00";
            when 5             => return "01";
            when 0             => return "10";
            when others        => return "11";
        end case;
    end function;
    -- paint modulus code (0 mod 4, 1 mod 5, 2 mod 6) from the pattern and the disc's paint count (npc 0 = 4, 1 = 5,
    -- 2 = 6): the alternate-sector patterns use every paint; angular patterns use the largest count dividing n
    function f_kmod(p : unsigned(2 downto 0); npc : unsigned(1 downto 0)) return unsigned is
    begin
        if npc = "00" or p = 0 or p = 6 then return "00"; end if;
        if p >= 1 and p <= 4 then return npc; end if;
        if npc = "10" then return "10"; end if;
        return "00";
    end function;
    function f_mod3(x : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(x) is
            when 0 | 3 | 6 | 9 | 12 | 15 => return "00";
            when 1 | 4 | 7 | 10 | 13     => return "01";
            when others                  => return "10";
        end case;
    end function;
    function f_mod5(x : unsigned(4 downto 0)) return unsigned is
    begin
        case to_integer(x) is
            when 0 | 5 | 10 | 15 | 20 | 25 | 30 => return "000";
            when 1 | 6 | 11 | 16 | 21 | 26 | 31 => return "001";
            when 2 | 7 | 12 | 17 | 22 | 27      => return "010";
            when 3 | 8 | 13 | 18 | 23 | 28      => return "011";
            when others                         => return "100";
        end case;
    end function;
    function f_mod6(b0 : std_logic; m3 : unsigned(1 downto 0)) return unsigned is
    begin
        if b0 = '0' then
            case m3 is
                when "00"   => return "000";
                when "01"   => return "100";
                when others => return "010";
            end case;
        else
            case m3 is
                when "00"   => return "011";
                when "01"   => return "001";
                when others => return "101";
            end case;
        end if;
    end function;

    -- stepped knobs: a new zone is taken 8 counts inside it, except at the two ends of the range; at program load
    -- the firmware writes a labelled default as its label INDEX, so a value under N before the knob has moved is
    -- the index itself
    function f_step8(v : unsigned(9 downto 0); cur : unsigned(2 downto 0); mv : std_logic) return unsigned is
    begin
        if mv = '0' and v < 8 then return v(2 downto 0); end if;
        if (v(6 downto 0) >= 8 and v(6 downto 0) <= 119) or (v(9 downto 7) = "000" and v(6 downto 0) < 8)
           or (v(9 downto 7) = "111" and v(6 downto 0) > 119) then
            return v(9 downto 7);
        end if;
        return cur;
    end function;
    function f_step4(v : unsigned(9 downto 0); cur : unsigned(1 downto 0); mv : std_logic) return unsigned is
    begin
        if mv = '0' and v < 4 then return v(1 downto 0); end if;
        if (v(7 downto 0) >= 8 and v(7 downto 0) <= 247) or (v(9 downto 8) = "00" and v(7 downto 0) < 8)
           or (v(9 downto 8) = "11" and v(7 downto 0) > 247) then
            return v(9 downto 8);
        end if;
        return cur;
    end function;

    -- knob glide (Q.6): 1/16 of the gap a field (arithmetic shift: it settles within a quarter count)
    function f_glide(g : unsigned(15 downto 0); t : unsigned(15 downto 0)) return unsigned is
        variable d : unsigned(16 downto 0);
        variable r : unsigned(16 downto 0);
    begin
        d := ('0' & t) - ('0' & g);
        r := ('0' & g) + (d(16) & d(16) & d(16) & d(16) & d(16 downto 4));
        return r(15 downto 0);
    end function;

    -- the vignette's partial product: x (b0 + 2 b1) << s (unsigned: no sign copies on the adder)
    function f_pp(x : unsigned(7 downto 0); b : unsigned(1 downto 0); sh : natural) return unsigned is
        variable g0, g1 : unsigned(11 downto 0);
    begin
        g0 := (others => '0'); g1 := (others => '0');
        if b(0) = '1' then g0 := shift_left(resize(x, 12), sh); end if;
        if b(1) = '1' then g1 := shift_left(resize(x, 12), sh + 1); end if;
        return g0 + g1;
    end function;

    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    -- sync ring
    type t_yr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal yr : t_yr := (others => "1110");
    attribute no_rw_check of yr : signal is true;
    signal y_wp, y_rp : unsigned(7 downto 0) := (others => '0');
    signal y_q  : std_logic_vector(3 downto 0) := "1110";
    type t_sy is array (59 to C_SO) of std_logic_vector(2 downto 0);
    signal s_sy : t_sy := (others => "111");
    -- camera ring (source avid, luma >> 2)
    type t_cr is array (0 to 255) of std_logic_vector(8 downto 0);
    signal cr : t_cr := (others => (others => '0'));
    attribute no_rw_check of cr : signal is true;
    signal c_wp, c_rp : unsigned(7 downto 0) := (others => '0');
    signal c_q  : std_logic_vector(8 downto 0) := (others => '0');
    -- camera cell store (the vertical one-pole's state per 8-pixel cell)
    type t_cs is array (0 to 255) of std_logic_vector(11 downto 0);
    signal csm : t_cs := (others => (others => '0'));
    attribute no_rw_check of csm : signal is true;
    signal cs_ra, cs_wa : unsigned(7 downto 0) := (others => '0');
    signal cs_q, cs_wd : std_logic_vector(11 downto 0) := (others => '0');
    signal cs_we : std_logic := '0';
    -- keyer line buffer {class 6, age 4}
    type t_kb is array (0 to 2047) of std_logic_vector(9 downto 0);
    signal kb : t_kb := (others => (others => '0'));
    attribute no_rw_check of kb : signal is true;
    signal kb_ra, kb_wa : unsigned(10 downto 0) := (others => '0');
    signal kb_q, kb_q2, kb_wd : std_logic_vector(9 downto 0) := (others => '0');
    signal kb_we : std_logic := '0';
    -- ROMs
    type t_u9x2 is array (0 to 1) of unsigned(8 downto 0);
    type t_v8x2 is array (0 to 1) of std_logic_vector(7 downto 0);
    signal sh_a : t_u9x2 := (others => (others => '0'));
    signal sh_q : t_v8x2 := (others => (others => '0'));
    signal col_a : unsigned(8 downto 0) := (others => '0');
    signal col_q : std_logic_vector(31 downto 0) := (others => '0');
    signal dst_a : unsigned(10 downto 0) := (others => '0');
    signal dst_q : std_logic_vector(1 downto 0) := "00";
    signal lgc_a : unsigned(8 downto 0) := (others => '0');
    signal lgc_q : std_logic_vector(7 downto 0) := (others => '0');
    -- output chroma ring
    type t_dl is array (0 to 15) of std_logic_vector(15 downto 0);
    signal da : t_dl := (others => (others => '0'));
    attribute no_rw_check of da : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_fa : std_logic_vector(15 downto 0) := (others => '0');

    -- generated avid: s_gav_sr(k) = avid of the stage-(k+2) pixel (taps 0, 1 and 58 .. in fabric)
    type t_bit_shift is array (0 to C_LAT + 3) of std_logic;
    signal s_gav_sr : t_bit_shift := (others => '0');
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- timing, zone, width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(7 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal m_xs   : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal m_x0   : signed(16 downto 0) := to_signed(-15352, 17);
    signal m_vs   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal m_tcls : unsigned(2 downto 0) := (others => '0');
    signal m_hub  : unsigned(10 downto 0) := to_unsigned(23, 11);
    signal m_oxp  : unsigned(6 downto 0) := to_unsigned(40, 7);
    signal m_ox0  : unsigned(15 downto 0) := to_unsigned(27040, 16);
    signal m_oyp  : unsigned(7 downto 0) := to_unsigned(45, 8);
    -- stepped knobs (decoded continuously, latched per field)
    signal d_pa, d_pb : unsigned(2 downto 0) := (others => '0');
    signal d_ps : unsigned(1 downto 0) := (others => '0');
    signal d_ma, d_mb, d_ms : std_logic := '0';

    -- per-field values
    type t_bx2   is array (0 to 1) of std_logic;
    type t_u2x2  is array (0 to 1) of unsigned(1 downto 0);
    type t_u3x2  is array (0 to 1) of unsigned(2 downto 0);
    signal c_pat  : t_u3x2 := (to_unsigned(0, 3), to_unsigned(1, 3));
    signal c_paint : unsigned(1 downto 0) := (others => '0');
    signal c_bold, c_single, c_glow, c_lant, c_osc : std_logic := '0';
    signal c_nhi, c_ls : t_bx2 := (others => '0');
    signal c_nlo, c_kind, c_bmode, c_kmod : t_u2x2 := (others => "00");
    signal c_vsel : t_u3x2 := (others => "000");
    signal c_invA, c_invB : unsigned(15 downto 0) := to_unsigned(16980, 16);
    signal c_c06  : unsigned(12 downto 0) := to_unsigned(2371, 13);
    signal c_lc   : unsigned(15 downto 0) := to_unsigned(15577, 16);
    signal c_offB : unsigned(10 downto 0) := to_unsigned(973, 11);
    signal c_W    : unsigned(13 downto 0) := to_unsigned(2980, 14);
    signal c_G    : unsigned(5 downto 0) := to_unsigned(38, 6);
    -- the sequencer's state
    signal q_k3   : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal q_g12  : unsigned(15 downto 0) := to_unsigned(32768, 16);
    signal q_e    : unsigned(11 downto 0) := to_unsigned(1536, 12);
    signal q_br   : unsigned(15 downto 0) := (others => '0');
    signal q_av   : unsigned(9 downto 0) := (others => '0');
    signal q_neg, q_dead : std_logic := '0';
    signal q_spd  : unsigned(15 downto 0) := (others => '0');
    signal q_oct  : unsigned(2 downto 0) := (others => '0');
    signal q_crank : unsigned(19 downto 0) := to_unsigned(94372, 20);    -- 0.09 turn
    signal q_turn  : unsigned(19 downto 0) := to_unsigned(524288, 20);   -- 0.5 turn
    signal o_t1, o_t2 : unsigned(15 downto 0) := (others => '0');
    signal m_a, m_b : unsigned(15 downto 0) := (others => '0');
    signal m_p    : unsigned(31 downto 0) := (others => '0');
    signal m_n    : unsigned(4 downto 0) := (others => '0');
    signal m_go   : std_logic := '0';

    -- beam
    signal b_x   : signed(16 downto 0) := (others => '0');
    signal l_y   : signed(23 downto 0) := (others => '0');

    -- CORDIC, the per-sample pipeline, interpolators
    signal q16   : unsigned(3 downto 0) := (others => '0');
    signal cq_shx, cq_shy : unsigned(2 downto 0) := (others => '0');
    signal cq_ai : unsigned(3 downto 0) := (others => '0');
    signal cq_ld, cq_x, cq_r, cq_y : std_logic := '0';
    signal cu_x, cu_y : signed(15 downto 0) := (others => '0');
    signal cu_z  : unsigned(15 downto 0) := (others => '0');
    signal pg_x  : signed(15 downto 0) := (others => '0');
    signal ux, ut, uxA, uxB : unsigned(15 downto 0) := (others => '0');
    signal rm_mc : unsigned(15 downto 0) := (others => '0');
    signal rm_pa, rm_pb : unsigned(15 downto 0) := (others => '0');
    signal rm_aa, rm_ab : unsigned(15 downto 0) := (others => '0');
    signal ra_r, rb_r, ra_r2, rb_r2 : unsigned(15 downto 0) := (others => '0');
    signal mr1, mr2 : unsigned(10 downto 0) := (others => '0');
    signal lg_v  : unsigned(16 downto 0) := (others => '0');
    signal lg_c  : unsigned(4 downto 0) := (others => '0');
    signal lg_m  : unsigned(9 downto 0) := (others => '0');
    signal lg_e  : unsigned(4 downto 0) := (others => '0');
    signal lg_cr : unsigned(7 downto 0) := (others => '0');
    signal lg_l  : unsigned(15 downto 0) := (others => '0');
    signal wm_mc, wm_acc : unsigned(18 downto 0) := (others => '0');
    signal wm_mp : unsigned(13 downto 0) := (others => '0');
    signal ls1, ls_a, ls_b : unsigned(15 downto 0) := (others => '0');
    signal ta_n, tb_n : unsigned(15 downto 0) := (others => '0');
    signal wa, w115 : unsigned(19 downto 0) := (others => '0');
    signal wb    : unsigned(13 downto 0) := (others => '0');
    type t_u20x2 is array (0 to 1) of unsigned(19 downto 0);
    type t_u16x2 is array (0 to 1) of unsigned(15 downto 0);
    type t_s16x2 is array (0 to 1) of signed(15 downto 0);
    type t_s17x2 is array (0 to 1) of signed(16 downto 0);
    signal it_acc : t_u20x2 := (others => (others => '0'));
    signal it_d   : t_s16x2 := (others => (others => '0'));
    signal it_prev : t_u16x2 := (others => (others => '0'));
    type t_u17x2 is array (0 to 1) of unsigned(16 downto 0);
    type t_u13x2 is array (0 to 1) of unsigned(12 downto 0);
    type t_s14x2 is array (0 to 1) of signed(13 downto 0);
    signal ir_acc : t_u17x2 := (others => (others => '0'));
    signal ir_d   : t_s14x2 := (others => (others => '0'));
    signal ir_prev : t_u13x2 := (others => (others => '0'));
    signal im_acc : unsigned(14 downto 0) := (others => '0');
    signal im_d   : signed(11 downto 0) := (others => '0');
    signal im_prev : unsigned(10 downto 0) := (others => '0');

    -- camera
    signal k_av1, k_f1, k_f2 : std_logic := '0';
    signal k_lin : unsigned(7 downto 0) := (others => '0');
    signal k_col : unsigned(10 downto 0) := (others => '0');
    signal k_lc  : unsigned(2 downto 0) := (others => '0');
    signal k_cell, k_fcell, k_c2 : unsigned(7 downto 0) := (others => '0');
    signal k_acc, k_sum8 : unsigned(10 downto 0) := (others => '0');
    signal k_cur, k_old, k_new : unsigned(11 downto 0) := (others => '0');
    signal k_lv  : unsigned(11 downto 0) := (others => '0');
    signal k_h1, k_h2 : unsigned(15 downto 0) := (others => '0');
    signal k_gl, k_gh : unsigned(10 downto 0) := (others => '0');
    signal k_fg  : unsigned(7 downto 0) := (others => '0');
    signal k_push : unsigned(9 downto 0) := (others => '0');
    signal k_pa, k_pb : unsigned(10 downto 0) := (others => '0');
    signal k_lev, k_lev2 : unsigned(1 downto 0) := "00";
    type t_lv is array (58 to 63) of unsigned(1 downto 0);
    signal p_lev : t_lv := (others => "00");
    signal o_px, o_pxl, o_pl : unsigned(15 downto 0) := (others => '0');
    signal o_s   : unsigned(8 downto 0) := (others => '0');
    signal o_val : unsigned(7 downto 0) := to_unsigned(110, 8);

    -- pixel path (pN_ = the value for the pixel at stage N)
    type t_u4x2  is array (0 to 1) of unsigned(3 downto 0);
    type t_u5x2  is array (0 to 1) of unsigned(4 downto 0);
    type t_u8x2  is array (0 to 1) of unsigned(7 downto 0);
    type t_s8x2  is array (0 to 1) of signed(7 downto 0);
    type t_u14x2 is array (0 to 1) of unsigned(13 downto 0);
    signal p55_a  : t_u20x2 := (others => (others => '0'));
    signal p56_ns, p57_ns, p58_ns : t_u14x2 := (others => (others => '0'));
    signal p58_t  : t_u8x2 := (others => (others => '0'));
    signal p58_q, p59_v, p60_v : t_s17x2 := (others => (others => '0'));
    signal p59_pl, p59_ph : t_u16x2 := (others => (others => '0'));
    signal p59_ia, p60_ia : t_u4x2 := (others => (others => '0'));
    signal p61_bd : t_s8x2 := (others => (others => '0'));
    signal p61_cl, p62_cl, p63_cl : t_u2x2 := (others => "00");
    signal p62_m3 : t_u4x2 := (others => (others => '0'));
    signal p62_m5 : t_u5x2 := (others => (others => '0'));
    signal p62_u10 : t_u2x2 := (others => "00");
    signal p63_pi : t_u3x2 := (others => "000");
    signal p64_ca, p65_ca, p66_ca : unsigned(8 downto 0) := (others => '0');
    signal p64_cls, p65_cls, p66_cls : std_logic_vector(5 downto 0) := (others => '0');
    signal kx, kxw : unsigned(10 downto 0) := (others => '0');
    signal k_first : std_logic := '1';
    signal p66_dh, p66_dv : unsigned(3 downto 0) := (others => '1');
    signal p69_hub, p69_lan, p69_ink : std_logic := '0';
    signal p69_vq, p70_vq : unsigned(3 downto 0) := (others => '0');
    signal p69_col : std_logic_vector(31 downto 0) := (others => '0');
    signal p70_k, p70_out : std_logic := '0';
    signal p70_y, p70_u, p70_v, p70_y3, p70_u3, p70_v3 : unsigned(9 downto 0) := (others => '0');
    signal p71_xy, p71_xu, p71_xv, p72_xy : unsigned(10 downto 0) := (others => '0');
    signal p71_ay, p71_by, p72_sy : unsigned(11 downto 0) := (others => '0');
    signal p71_mu, p71_mv : unsigned(7 downto 0) := (others => '0');
    signal p72_u, p72_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_yc : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uc, s_vc : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_u81, s_v81, s_u82, s_v82 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_yd is array (1 to 6) of unsigned(9 downto 0);
    signal s_yd : t_yd := (others => to_unsigned(64, 10));
    signal s_y81, s_y82 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uo, s_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_yr : process(clk)
    begin
        if rising_edge(clk) then
            y_q <= yr(to_integer(y_rp));
            yr(to_integer(y_wp)) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n & g_avid;
            y_wp <= y_wp + 1;
            y_rp <= y_wp - 56;                      -- y_q = stage 59: s_gav_sr(58) = avid of the stage-60 pixel; s_sy(k) = stage k + 1
            s_sy(59) <= y_q(3 downto 1);
            for k in 60 to C_SO loop s_sy(k) <= s_sy(k - 1); end loop;
        end if;
    end process p_yr;

    p_cr : process(clk)
    begin
        if rising_edge(clk) then
            c_q <= cr(to_integer(c_rp));
            cr(to_integer(c_wp)) <= data_in.avid & data_in.y(9 downto 2);
            c_wp <= c_wp + 1;
            c_rp <= c_wp - C_D0;
        end if;
    end process p_cr;

    p_cs : process(clk)
    begin
        if rising_edge(clk) then
            cs_q <= csm(to_integer(cs_ra));
            if cs_we = '1' then csm(to_integer(cs_wa)) <= cs_wd; end if;
        end if;
    end process p_cs;

    p_kb : process(clk)
    begin
        if rising_edge(clk) then
            kb_q <= kb(to_integer(kb_ra));
            if kb_we = '1' then kb(to_integer(kb_wa)) <= kb_wd; end if;
        end if;
    end process p_kb;

    p_sh0 : process(clk)
    begin
        if rising_edge(clk) then
            sh_q(0) <= C_CT_SHP(to_integer(sh_a(0)));
        end if;
    end process p_sh0;
    p_sh1 : process(clk)
    begin
        if rising_edge(clk) then
            sh_q(1) <= C_CT_SHP(to_integer(sh_a(1)));
        end if;
    end process p_sh1;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            col_q <= C_CT_COL(to_integer(col_a));
            dst_q <= C_CT_DST(to_integer(dst_a));
            lgc_q <= C_CT_LOGC(to_integer(lgc_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    m_xs <= to_unsigned(32, 6); m_x0 <= to_signed(-11504, 17);
                    m_oxp <= to_unsigned(80, 7); m_ox0 <= to_unsigned(36664, 16);
                    m_hub <= to_unsigned(52, 11);
                when 5 | 6 | 14 =>
                    m_xs <= to_unsigned(24, 6); m_x0 <= to_signed(-15348, 17);
                    m_oxp <= to_unsigned(60, 7); m_ox0 <= to_unsigned(27040, 16);
                    m_hub <= to_unsigned(35, 11);
                when 1 | 2 | 10 =>
                    m_xs <= to_unsigned(16, 6); m_x0 <= to_signed(-15352, 17);
                    m_oxp <= to_unsigned(40, 7); m_ox0 <= to_unsigned(27040, 16);
                    m_hub <= to_unsigned(46, 11);
                when others =>
                    m_xs <= to_unsigned(16, 6); m_x0 <= to_signed(-15352, 17);
                    m_oxp <= to_unsigned(40, 7); m_ox0 <= to_unsigned(27040, 16);
                    m_hub <= to_unsigned(23, 11);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 1 | 2 | 10 => m_tcls <= "001"; m_oyp <= to_unsigned(90, 8);
                when 5 | 6 | 14 => m_tcls <= "010"; m_oyp <= to_unsigned(68, 8);
                when 4          => m_tcls <= "011"; m_oyp <= to_unsigned(101, 8);
                when 12         => m_tcls <= "100"; m_oyp <= to_unsigned(84, 8);
                when 0          => m_tcls <= "101"; m_oyp <= to_unsigned(200, 8);
                when 8          => m_tcls <= "110"; m_oyp <= to_unsigned(169, 8);
                when others     => m_tcls <= "000"; m_oyp <= to_unsigned(45, 8);
            end case;
            m_vs <= f_vstep_y(s_tid);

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
            elsif s_zc /= 255 then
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
            end if;
            g_wm1 <= s_w - 1;

            -- K1 / K2 Disc (8 patterns), K4 Paint (4 sets)
            d_pa <= f_step8(unsigned(registers_in(0)), d_pa, d_ma);
            d_pb <= f_step8(unsigned(registers_in(1)), d_pb, d_mb);
            d_ps <= f_step4(unsigned(registers_in(3)), d_ps, d_ms);
            if unsigned(registers_in(0)) >= 16 then d_ma <= '1'; end if;
            if unsigned(registers_in(1)) >= 16 then d_mb <= '1'; end if;
            if unsigned(registers_in(3)) >= 16 then d_ms <= '1'; end if;

            s_gav_sr(0) <= g_avid; s_gav_sr(1) <= s_gav_sr(0);
            s_gav_sr(58) <= y_q(0);
            for i in 59 to C_LAT + 3 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Field sequencer (zone clocks 4 .. 126): the knob holds and Twist's glide, Scale's exponentials (1 / pA, 0.6 pA;
    -- 2^f ~ 1 + f, exact at the default), disc B's breathing, Twist's W, the camera gain, the crank and the slow
    -- turn.  One serial multiplier (16 x 16, result 20 clocks after its start slot; m_b doubles as the operand
    -- scratch).  The log offset Lc = log2 (0.6 pA) is measured by the per-sample log unit itself (p_cordic forces
    -- the radius to 0 in the zone), so the Twist term is exactly 0 at the centre.
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_m  : unsigned(16 downto 0);
        variable v_d  : signed(10 downto 0);
        variable v_k  : unsigned(9 downto 0);
        variable v_tu : unsigned(7 downto 0);
        variable v_s20 : unsigned(19 downto 0);
        variable v_npa, v_npb : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            -- the serial multiplier
            m_go <= '0';
            if m_go = '1' then
                m_p <= (others => '0'); m_n <= to_unsigned(16, 5);
            elsif m_n /= 0 then
                if m_b(0) = '1' then v_m := ('0' & m_p(31 downto 16)) + ('0' & m_a);
                else v_m := '0' & m_p(31 downto 16); end if;
                m_p <= v_m & m_p(15 downto 1);
                m_b <= '0' & m_b(15 downto 1);
                m_n <= m_n - 1;
            end if;
            v_tu := f_triu(q_br);

            if s_zone = '1' then
                case to_integer(s_zc) is
                    when 4 =>
                        c_bold <= registers_in(6)(0); c_single <= registers_in(6)(1); c_glow <= registers_in(6)(2);
                        c_lant <= registers_in(6)(3); c_osc <= registers_in(6)(4);
                        c_pat(0) <= d_pa; c_pat(1) <= d_pb; c_paint <= d_ps;
                        -- K3 pot jitter: a +-1 count hold
                        v_d := signed('0' & unsigned(registers_in(2))) - signed('0' & q_k3);
                        if v_d > 1 or v_d < -1 then q_k3 <= unsigned(registers_in(2)); end if;
                    when 6 =>
                        q_g12 <= f_glide(q_g12, unsigned(registers_in(7)) & "000000");
                    when 8 =>
                        -- E = 3 x K3 (Q.10 octaves: three octaves of band size)
                        q_e <= resize(q_k3, 12) + shift_left(resize(q_k3, 12), 1);
                        if c_paint = "00" then v_npa := "00"; else v_npa := "10"; end if;
                        case c_paint is
                            when "00"   => v_npb := "00";
                            when "10"   => v_npb := "01";
                            when others => v_npb := "10";
                        end case;
                        for d in 0 to 1 loop
                            c_nhi(d) <= f_nhi(c_pat(d)); c_nlo(d) <= f_nlo(c_pat(d)); c_kind(d) <= f_kind(c_pat(d));
                            c_vsel(d) <= f_vsel(c_pat(d)); c_bmode(d) <= f_bmode(c_pat(d));
                            if c_pat(d) = 7 then c_ls(d) <= '1'; else c_ls(d) <= '0'; end if;
                        end loop;
                        c_kmod(0) <= f_kmod(c_pat(0), v_npa);
                        c_kmod(1) <= f_kmod(c_pat(1), v_npb);
                    -- 1 / pA (x 2^26 / 26.348) = 5660 x 2^int x (1 + f)
                    when 10 =>
                        m_a <= resize("01" & q_e(9 downto 0), 16); m_b <= to_unsigned(5660, 16); m_go <= '1';
                    when 30 =>
                        case q_e(11 downto 10) is
                            when "00"   => c_invA <= m_p(25 downto 10);
                            when "01"   => c_invA <= m_p(24 downto 9);
                            when others => c_invA <= m_p(23 downto 8);
                        end case;
                    -- 0.6 pA (x 26.348) = 3161 x 2^-int x (2 - f)
                    when 31 =>
                        m_a <= resize("01" & not q_e(9 downto 0), 16); m_b <= to_unsigned(3161, 16);
                        m_go <= '1';
                    when 51 =>
                        case q_e(11 downto 10) is
                            when "00"   => c_c06 <= m_p(22 downto 10);
                            when "01"   => c_c06 <= m_p(23 downto 11);
                            when others => c_c06 <= m_p(24 downto 12);
                        end case;
                        q_br <= q_br + 84;
                    -- disc B breathes: pB = 118 / 150 pA x (1 + 0.049 tri), 1 / pB = 1 / pA x (43696 - 16 tu) / 32768
                    -- (tu = tri + 128); its log-spiral offset 3.96 ln (pA / pB) ~ 1229 - 2 tu (Q.10)
                    when 52 =>
                        m_b <= to_unsigned(43696, 16) - shift_left(resize(v_tu, 16), 4);
                        c_offB <= to_unsigned(1229, 11) - shift_left(resize(v_tu, 11), 1);
                    when 53 =>
                        m_a <= c_invA; m_go <= '1';
                    when 73 =>
                        c_invB <= m_p(30 downto 15);
                    -- W = 9037 x t (0.32 + 0.68 t) (~ 5 t^1.6 / 2 pi in Q.8 per log2 unit)
                    when 74 =>
                        m_a <= q_g12; m_b <= to_unsigned(6145, 16); m_go <= '1';
                    when 94 =>
                        m_b <= to_unsigned(2892, 16) + m_p(31 downto 16);
                    when 95 =>
                        m_a <= q_g12; m_go <= '1';
                    when 115 =>
                        c_W   <= m_p(29 downto 16);
                        c_G   <= C_CT_GAIN(to_integer(unsigned(registers_in(5)(9 downto 4))));
                        c_lc  <= lg_l;
                    -- K5 Crank: |v| < 24 still; else (64 + u mod 64) << (u / 64) (Q.20 turns a field), u = |v| - 24
                    when 116 =>
                        v_k := unsigned(registers_in(4));
                        if v_k(9) = '1' then q_neg <= '0'; q_av <= resize(v_k(8 downto 0), 10);
                        else q_neg <= '1'; q_av <= to_unsigned(512, 10) - v_k; end if;
                    when 117 =>
                        if q_av < 24 then q_dead <= '1'; q_av <= (others => '0');
                        else q_dead <= '0'; q_av <= q_av - 24; end if;
                    when 118 =>
                        if q_dead = '1' then q_spd <= (others => '0');
                        else q_spd <= resize("1" & q_av(5 downto 0), 16); end if;
                        q_oct <= q_av(8 downto 6);
                    when 119 | 120 | 121 | 122 | 123 | 124 | 125 =>
                        if q_oct /= 0 then q_spd <= shift_left(q_spd, 1); q_oct <= q_oct - 1; end if;
                    when 126 =>
                        -- the crank backwards adds the ones' complement (1 / 2^20 turn short: invisible)
                        v_s20 := resize(q_spd, 20);
                        if q_neg = '1' then v_s20 := not v_s20; end if;
                        q_crank <= q_crank + v_s20;
                        q_turn <= q_turn + 175;
                        o_t1 <= o_t1 + 35; o_t2 <= o_t2 - 23;
                    when others => null;
                end case;
            end if;
        end if;
    end process p_seq;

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
    -- Beam: X (virtual, Q.4) of the stage-3 pixel, running on through the blank; Y (Q.12) per line
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if s_gav_sr(0) = '1' and s_gav_sr(1) = '0' then
                b_x <= m_x0;
            else
                b_x <= b_x + signed(resize(m_xs, 17));
            end if;
            if s_zone = '1' and s_zc = 200 then
                l_y <= to_signed(-540 * 4096, 24) - signed(resize(m_vs & "000", 24));
            elsif g_start = '1' then
                l_y <= l_y + signed(resize(m_vs & "0000", 24));
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Polar module and the per-sample pipeline.  CORDIC (zoetrope's): q16 = 0 loads the stage-3 pixel's sample,
    -- 1 .. 8 full iterations, 9 rescales (the radius is forced to 0 in the vblank zone: the log unit then measures
    -- Lc = log2 (0.6 pA) for the sequencer), 10 .. 15 y only.  Then, for that sample:
    --   P0 q16 10 .. P1 q16 2 : R = M x 1/p, both discs (radix 4); log2 (M + 0.6 pA): normaliser (P0 10 .. P1 2),
    --                           correction ROM (P1 3 .. 5), Lg at P1 7
    --   P1 7 .. 14            : wind = (Lg - Lc) x W (radix 4, unsigned); log-spiral phase 2.75 (Lg - lpA) (8 .. 10)
    --   P1 15 .. P2 1         : theta A = theta - cA + wind, theta B = theta - cB - 1.15 wind
    --   P2 2                  : the angle interpolators reload (output: the stage-54 pixel's)
    --   P2 5                  : the R interpolators reload from the P2 2 holds (output: the stage-57 pixel's)
    --   P3 0                  : the radius interpolator reloads (output: the stage-68 pixel's)
    ---------------------------------------------------------------------------
    p_cordic : process(clk)
        type t_atn is array (0 to 15) of integer;
        constant C_ATN : t_atn := (8192, 4836, 2555, 1297, 651, 326, 163, 81, 41, 20, 10, 5, 3, 1, 0, 0);
        variable v_x, v_y, v_xs, v_ys : signed(15 downto 0);
        variable v_n  : unsigned(3 downto 0);
        variable v_ls : boolean;
        variable v_za : unsigned(15 downto 0);
        variable v_ra, v_rb : unsigned(17 downto 0);
        variable v_g0, v_g1 : unsigned(20 downto 0);
        variable v_df : signed(16 downto 0);
        variable v_r0, v_r1 : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            v_n := q16 + 1;
            v_ls := s_gav_sr(0) = '1' and s_gav_sr(1) = '0';
            if v_ls then
                q16 <= (others => '0');
                cq_ld <= '1'; cq_x <= '0'; cq_r <= '0'; cq_y <= '0';
            else
                q16 <= v_n;
                cq_ld <= '0'; cq_x <= '0'; cq_r <= '0'; cq_y <= '0';
                if v_n = 0 then cq_ld <= '1';
                elsif v_n <= 8 then cq_x <= '1'; cq_y <= '1';
                elsif v_n = 9 then cq_r <= '1';
                else cq_y <= '1'; end if;
            end if;
            if v_n <= 8 then cq_shx <= resize(v_n - 1, 3); else cq_shx <= "000"; end if;
            if v_n <= 8 then cq_shy <= resize(v_n - 1, 3); else cq_shy <= resize(v_n - 10, 3); end if;
            if v_n = 0 then cq_ai <= "0000"; elsif v_n <= 8 then cq_ai <= v_n - 1; else cq_ai <= v_n - 2; end if;
            -- x, y (Q.4 virtual px; the left half pre-rotated by a half turn)
            v_x := cu_x; v_y := cu_y;
            v_xs := shift_right(v_x, to_integer(cq_shy)); v_ys := shift_right(v_y, to_integer(cq_shx));
            if cq_x = '1' then
                if v_y(15) = '0' then cu_x <= v_x + v_ys; else cu_x <= v_x - v_ys; end if;
            elsif cq_ld = '1' then
                cu_x <= resize(b_x, 16) xor (15 downto 0 => b_x(16));
            elsif cq_r = '1' then
                cu_x <= shift_right(v_x, 8);
            end if;
            if cq_y = '1' then
                if v_y(15) = '0' then cu_y <= v_y - v_xs; else cu_y <= v_y + v_xs; end if;
            elsif cq_ld = '1' then
                cu_y <= resize(shift_right(l_y, 8), 16) xor (15 downto 0 => b_x(16));
            end if;
            if v_y(15) = '0' then v_za := to_unsigned(C_ATN(to_integer(cq_ai)), 16);
            else v_za := to_unsigned(65536 - C_ATN(to_integer(cq_ai)), 16); end if;
            if cq_y = '1' then
                cu_z <= cu_z + v_za;
            elsif cq_ld = '1' then
                if b_x(16) = '1' then cu_z <= to_unsigned(32768, 16); else cu_z <= (others => '0'); end if;
            end if;
            if q16 = 9 then
                if s_zone = '1' then pg_x <= (others => '0'); else pg_x <= cu_x; end if;
            end if;
            if q16 = 0 then ux <= cu_z; end if;
            if q16 = 1 then ut <= ux - q_turn(19 downto 4); end if;
            if q16 = 2 then uxA <= ut - q_crank(19 downto 4); uxB <= ut + q_crank(19 downto 4); end if;

            -- R = M x 1/p (both discs; radix 4, steps at q16 11 .. 2)
            if q16 = 10 then
                rm_mc <= unsigned(pg_x(15 downto 0));
                rm_pa <= c_invA; rm_pb <= c_invB;
                rm_aa <= (others => '0'); rm_ab <= (others => '0');
            else
                v_ra := resize(rm_aa, 18); v_rb := resize(rm_ab, 18);
                if rm_pa(0) = '1' then v_ra := v_ra + resize(rm_mc, 18); end if;
                if rm_pa(1) = '1' then v_ra := v_ra + shift_left(resize(rm_mc, 18), 1); end if;
                if rm_pb(0) = '1' then v_rb := v_rb + resize(rm_mc, 18); end if;
                if rm_pb(1) = '1' then v_rb := v_rb + shift_left(resize(rm_mc, 18), 1); end if;
                rm_aa <= v_ra(17 downto 2); rm_ab <= v_rb(17 downto 2);
                rm_pa <= "00" & rm_pa(15 downto 2); rm_pb <= "00" & rm_pb(15 downto 2);
            end if;
            if q16 = 3 then
                ra_r <= rm_aa; rb_r <= rm_ab;
                mr1 <= unsigned(pg_x(14 downto 4));
            end if;
            if q16 = 2 then
                ra_r2 <= ra_r; rb_r2 <= rb_r; mr2 <= mr1;
            end if;

            -- log2 (M + 0.6 pA): normalise to bit 16 (shifts of 4, 2, 1), then the correction ROM
            if q16 = 10 then
                lg_v <= resize(unsigned(pg_x), 17) + resize(c_c06, 17); lg_c <= (others => '0');
            elsif q16 >= 11 or q16 <= 2 then
                if lg_v(16 downto 13) = "0000" and lg_c <= 12 then
                    lg_v <= lg_v(12 downto 0) & "0000"; lg_c <= lg_c + 4;
                elsif lg_v(16 downto 15) = "00" and lg_c <= 14 then
                    lg_v <= lg_v(14 downto 0) & "00"; lg_c <= lg_c + 2;
                elsif lg_v(16) = '0' and lg_c <= 15 then
                    lg_v <= lg_v(15 downto 0) & '0'; lg_c <= lg_c + 1;
                end if;
            end if;
            if q16 = 3 then
                lgc_a <= lg_v(15 downto 7);
                lg_m  <= lg_v(15 downto 6);
                lg_e  <= to_unsigned(20, 5) - lg_c;
            end if;
            if q16 = 5 then lg_cr <= unsigned(lgc_q); end if;
            if q16 = 6 then
                lg_l <= (lg_e & "0000000000") + resize(lg_m, 16) + resize(lg_cr, 16);
            end if;

            -- wind = (Lg - Lc) x W >> 8 (Lg - Lc >= 0; radix 4, right-shift form, 7 steps at q16 8 .. 14)
            if q16 = 7 then
                v_df := signed('0' & lg_l) - signed('0' & c_lc);
                if v_df(16) = '1' then wm_mc <= (others => '0');
                else wm_mc <= unsigned(v_df(12 downto 0)) & "000000"; end if;
                wm_mp <= c_W;
                wm_acc <= (others => '0');
            elsif q16 >= 8 and q16 <= 14 then
                v_g0 := (others => '0'); v_g1 := (others => '0');
                if wm_mp(0) = '1' then v_g0 := resize(wm_mc, 21); end if;
                if wm_mp(1) = '1' then v_g1 := shift_left(resize(wm_mc, 21), 1); end if;
                v_g0 := resize(wm_acc, 21) + v_g0 + v_g1;
                wm_acc <= v_g0(20 downto 2);
                wm_mp <= "00" & wm_mp(13 downto 2);
            end if;
            -- the log-spiral phase, Q.10 band units: 2.75 (Lg - Lc) = 3.96 ln (1 + qA / 0.6) (the same clamped
            -- difference as the wind: wm_mc = 64 (Lg - Lc)); disc B adds 3.96 ln (pA / pB)
            if q16 = 8 then ls1 <= resize(wm_mc(18 downto 5), 16) + resize(wm_mc(18 downto 7), 16); end if;
            if q16 = 9 then ls_a <= ls1 + resize(wm_mc(18 downto 8), 16); end if;
            if q16 = 10 then ls_b <= ls_a + resize(c_offB, 16); end if;

            -- the disc angles
            if q16 = 15 then
                ta_n <= uxA + wm_acc(15 downto 0);
                wa <= resize(wm_acc, 20) + resize(wm_acc(18 downto 3), 20);
                wb <= resize(wm_acc(18 downto 6), 14) + resize(wm_acc(18 downto 7), 14);
            end if;
            if q16 = 0 then w115 <= wa + resize(wb, 20); end if;
            if q16 = 1 then tb_n <= uxB - w115(15 downto 0); end if;

            -- the interpolators (theta: the natural 16-bit wrap = the short way round)
            if q16 = 2 then
                it_acc(0) <= it_prev(0) & "0000"; it_d(0) <= signed(ta_n - it_prev(0)); it_prev(0) <= ta_n;
                it_acc(1) <= it_prev(1) & "0000"; it_d(1) <= signed(tb_n - it_prev(1)); it_prev(1) <= tb_n;
            else
                for d in 0 to 1 loop
                    it_acc(d) <= it_acc(d) + unsigned(resize(it_d(d), 20));
                end loop;
            end if;
            -- R (or the log-spiral phase) in Q.8 band units, 13 bits
            if c_ls(0) = '1' then v_r0 := ls_a(14 downto 2); else v_r0 := ra_r2(14 downto 2); end if;
            if c_ls(1) = '1' then v_r1 := ls_b(14 downto 2); else v_r1 := rb_r2(14 downto 2); end if;
            if q16 = 5 then
                ir_acc(0) <= ir_prev(0) & "0000";
                ir_d(0) <= signed('0' & v_r0) - signed('0' & ir_prev(0)); ir_prev(0) <= v_r0;
                ir_acc(1) <= ir_prev(1) & "0000";
                ir_d(1) <= signed('0' & v_r1) - signed('0' & ir_prev(1)); ir_prev(1) <= v_r1;
            else
                for d in 0 to 1 loop
                    ir_acc(d) <= ir_acc(d) + unsigned(resize(ir_d(d), 17));
                end loop;
            end if;
            if q16 = 0 then
                im_acc <= im_prev & "0000"; im_d <= signed('0' & mr2) - signed('0' & im_prev); im_prev <= mr2;
            else
                im_acc <= unsigned(signed(im_acc) + resize(im_d, 15));
            end if;
        end if;
    end process p_cordic;

    ---------------------------------------------------------------------------
    -- Camera (kikuchi's filter-then-quantise path, on a stream 51 clocks behind data_in): luma (or S11's drifting
    -- triangle oscillators) in 8-pixel cells, a one-pole of 1/8 down the screen (the state lives in the cell store),
    -- two one-poles of 1/8 across, x the K6 gain -> push (Q.10 band units) and the tone level, for the stage-57
    -- pixel
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_d : signed(13 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_g : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            -- the oscillators: f = 6 + 0.406 (tri (x / 1638 + drift) + tri (y / 1456 - drift)), unsigned triangles
            if s_zone = '1' then
                o_pl <= to_unsigned(41047, 16) + o_t2;
            elsif k_av1 = '1' and c_q(8) = '0' then
                o_pl <= o_pl + m_oyp;
            end if;
            o_pxl <= m_ox0 + o_t1;
            if c_q(8) = '0' then
                o_px <= o_pxl;
            else
                o_px <= o_px + m_oxp;
            end if;
            o_s   <= resize(f_triu(o_px), 9) + resize(f_triu(o_pl), 9);
            o_val <= resize(shift_right(o_s, 2) + shift_right(o_s, 3) + shift_right(o_s, 5), 8) + 6;

            -- 1: sample (luma 0 .. 219 above black), the cell counter
            k_av1 <= c_q(8);
            v_l := unsigned(c_q(7 downto 0));
            if c_osc = '1' then k_lin <= o_val;
            elsif v_l > 16 then k_lin <= v_l - 16; else k_lin <= (others => '0'); end if;
            k_lc   <= k_col(2 downto 0);
            k_cell <= k_col(10 downto 3);
            if c_q(8) = '1' then
                k_col <= k_col + 1;
                cs_ra <= k_col(10 downto 3) + 1;
            else
                k_col <= (others => '0');
                cs_ra <= (others => '0');
            end if;
            -- 2: sum eight; at the eighth, take the cell's state (read a cell ahead) for the update
            k_f1 <= '0';
            if k_av1 = '0' then
                k_cur <= unsigned(cs_q);
            else
                if k_lc = 0 then k_acc <= resize(k_lin, 11); else k_acc <= k_acc + k_lin; end if;
                if k_lc = 7 then
                    k_sum8  <= k_acc + k_lin;
                    k_old   <= k_cur;
                    k_cur   <= unsigned(cs_q);
                    k_fcell <= k_cell;
                    k_f1    <= '1';
                end if;
            end if;
            -- 3: state += (2 sum8 - state) / 8 (the state = 16 x the cell's mean)
            k_f2 <= k_f1; k_c2 <= k_fcell;
            v_d := signed(resize(k_sum8 & '0', 14)) - signed(resize(k_old, 14));
            v_d := signed(resize(k_old, 14)) + shift_right(v_d, 3);
            if v_d < 0 then k_new <= (others => '0');
            elsif v_d > 4095 then k_new <= (others => '1');
            else k_new <= unsigned(v_d(11 downto 0)); end if;
            -- 4: write
            cs_we <= k_f2; cs_wa <= k_c2; cs_wd <= std_logic_vector(k_new);

            -- pixel side: the cell stream, two slews across (h2 = 256 x mean luma), the gain, levels and push
            k_lv <= unsigned(cs_q);
            v_e  := signed(resize(k_lv & "0000", 17)) - signed(resize(k_h1, 17));
            v_e  := signed(resize(k_h1, 17)) + shift_right(v_e, 3);
            k_h1 <= unsigned(v_e(15 downto 0));
            v_e  := signed(resize(k_h1, 17)) - signed(resize(k_h2, 17));
            v_e  := signed(resize(k_h2, 17)) + shift_right(v_e, 3);
            k_h2 <= unsigned(v_e(15 downto 0));
            k_gl <= resize(k_h2(15 downto 8) * c_G(2 downto 0), 11);
            k_gh <= resize(k_h2(15 downto 8) * c_G(5 downto 3), 11);
            v_g  := shift_left(resize(k_gh, 16), 3) + resize(k_gl, 16);
            if v_g(15 downto 13) /= "000" then k_fg <= (others => '1'); else k_fg <= v_g(12 downto 5); end if;
            if k_fg > 143 then k_lev <= "10"; elsif k_fg > 92 then k_lev <= "01"; else k_lev <= "00"; end if;
            k_push <= resize(k_fg & '0', 10) + resize(k_fg, 10) + resize(k_fg(7 downto 1), 10);
            k_pa <= resize(k_push, 11);
            k_pb <= resize(k_push, 11) + resize(k_push(9 downto 2), 11);
            k_lev2 <= k_lev;
        end if;
    end process p_cam;

    ---------------------------------------------------------------------------
    -- Pixel path: band shapers (55 .. 63), colour address and class (64), keyer (62 .. 68), paint, leading,
    -- lantern (68 .. 73)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_a, v_o : unsigned(19 downto 0);
        variable v_f  : unsigned(6 downto 0);
        variable v_t4, v_ad : signed(16 downto 0);
        variable v_st : unsigned(19 downto 0);
        variable v_b0 : signed(6 downto 0);
        variable v_u  : unsigned(6 downto 0);
        variable v_ca, v_cb : unsigned(2 downto 0);
        variable v_ka, v_kb : unsigned(1 downto 0);
        variable v_age, v_dh : unsigned(3 downto 0);
        variable v_im : unsigned(10 downto 0);
        variable v_3  : unsigned(11 downto 0);
        variable v_y, v_u10, v_v10 : unsigned(9 downto 0);
        variable v_xy, v_xu, v_xv : unsigned(9 downto 0);
        variable v_11 : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            for d in 0 to 1 loop
                -- 55: n x theta
                if c_nhi(d) = '1' then v_a := shift_left(resize(it_acc(d)(19 downto 4), 20), 3);
                else                   v_a := shift_left(resize(it_acc(d)(19 downto 4), 20), 2); end if;
                case c_nlo(d) is
                    when "01"   => v_o := shift_left(resize(it_acc(d)(19 downto 4), 20), 1);
                    when "10"   => v_o := shift_left(resize(it_acc(d)(19 downto 4), 20), 2);
                    when others => v_o := (others => '0');
                end case;
                p55_a(d) <= v_a + v_o;
                -- 56: the shape address (kind, the angle folded about the arm's middle); n theta in band units
                -- (Q.10: bits 13 .. 10 = the sector, bit 9 = the half-sector)
                if p55_a(d)(15) = '0' then v_f := p55_a(d)(14 downto 8); else v_f := not p55_a(d)(14 downto 8); end if;
                sh_a(d)   <= c_kind(d) & v_f;
                p56_ns(d) <= p55_a(d)(19 downto 6);
                -- 57 (block RAM), 58 (fabric copy); 58: the radial phase q = R + the camera push
                p57_ns(d) <= p56_ns(d); p58_ns(d) <= p57_ns(d);
                p58_t(d)  <= unsigned(sh_q(d));
                if d = 0 then p58_q(d) <= signed(resize(ir_acc(d)(16 downto 4) & "00", 17)) + signed(resize(k_pa, 17));
                else          p58_q(d) <= signed(resize(ir_acc(d)(16 downto 4) & "00", 17)) + signed(resize(k_pb, 17)); end if;
                -- 59: the band phase (petal q - s, wave q +- s, spirals q + n theta, else q); the star's partials
                -- (q - s as q + not s: one adder, 1/1024 band short)
                v_t4 := signed(resize(p58_t(d) & "00", 17));
                if c_vsel(d) = "001" or (c_vsel(d) = "010" and p58_ns(d)(9) = '1') then v_ad := not v_t4;
                elsif c_vsel(d) = "010" then v_ad := v_t4;
                elsif c_vsel(d) = "100" then v_ad := signed(resize(p58_ns(d), 17));
                else v_ad := (others => '0'); end if;
                p59_v(d) <= p58_q(d) + v_ad;
                p59_pl(d) <= resize(unsigned(p58_q(d)(14 downto 3)) * p58_t(d)(3 downto 0), 16);
                p59_ph(d) <= resize(unsigned(p58_q(d)(14 downto 3)) * p58_t(d)(7 downto 4), 16);
                p59_ia(d) <= p58_ns(d)(13 downto 10);
                -- 60: the star's product (q x f)
                if c_vsel(d) = "011" then
                    v_st := shift_left(resize(p59_ph(d), 20), 4) + resize(p59_pl(d), 20);
                    p60_v(d) <= signed(resize(v_st(19 downto 5), 17));
                else
                    p60_v(d) <= p59_v(d);
                end if;
                p60_ia(d) <= p59_ia(d);
                -- 61: the band and its class
                v_b0 := p60_v(d)(16 downto 10);
                case c_bmode(d) is
                    when "00" =>
                        p61_bd(d) <= v_b0 & p60_ia(d)(0);
                        p61_cl(d) <= unsigned(v_b0(1 downto 0));
                    when "01" =>
                        p61_bd(d) <= resize(v_b0, 8) + signed(resize(p60_ia(d), 8));
                        p61_cl(d) <= v_b0(0) & p60_ia(d)(0);
                    when "10" =>
                        p61_bd(d) <= signed(resize(p60_ia(d), 8));
                        p61_cl(d) <= p60_ia(d)(1 downto 0);
                    when others =>
                        p61_bd(d) <= resize(v_b0, 8);
                        p61_cl(d) <= unsigned(v_b0(1 downto 0));
                end case;
                -- 62: band + 60 (7 bits), its mod-3 and mod-5 digit sums
                v_u := unsigned(p61_bd(d)(6 downto 0)) + 60;
                p62_m3(d) <= resize(v_u(1 downto 0), 4) + resize(v_u(3 downto 2), 4) + resize(v_u(5 downto 4), 4)
                             + resize(v_u(6 downto 6), 4);
                p62_m5(d) <= resize(v_u(3 downto 0), 5) + resize(v_u(6 downto 4), 5);
                p62_u10(d) <= v_u(1 downto 0);
                p62_cl(d) <= p61_cl(d);
                -- 63: the paint index
                case c_kmod(d) is
                    when "01"   => p63_pi(d) <= f_mod5(p62_m5(d));
                    when "10"   => p63_pi(d) <= f_mod6(p62_u10(d)(0), f_mod3(p62_m3(d)));
                    when others => p63_pi(d) <= '0' & p62_u10(d);
                end case;
                p63_cl(d) <= p62_cl(d);
            end loop;
            -- the camera's level, 57 .. 63
            p_lev(58) <= k_lev2;
            for i in 59 to 63 loop p_lev(i) <= p_lev(i - 1); end loop;

            -- 64: the colour address and the keyer's class (S8 Single and the camera's tones override)
            v_ca := p63_pi(0); v_cb := p63_pi(1); v_ka := p63_cl(0); v_kb := p63_cl(1);
            if p_lev(63) = "10" then v_ca := "110"; v_ka := "00"; end if;
            if c_single = '1' or p_lev(63) /= "00" then v_cb := "111"; v_kb := "00"; end if;
            p64_ca  <= c_paint & c_glow & v_ca & v_cb;
            p64_cls <= std_logic_vector(v_ka) & std_logic_vector(v_kb) & std_logic_vector(p_lev(63));
            p65_ca  <= p64_ca; p66_ca <= p65_ca; col_a <= p66_ca;
            p65_cls <= p64_cls; p66_cls <= p65_cls;

            -- keyer: 62 the column (kb_ra at 63, kb_q 64, kb_q2 65); 65 the age and the write-back, the run;
            -- 66 the distance table (dst_q at 68)
            if s_gav_sr(60) = '1' then kx <= kx + 1; else kx <= (others => '0'); end if;
            kb_ra <= kx;
            kb_q2 <= kb_q;
            if s_zone = '1' then k_first <= '1';
            elsif s_gav_sr(63) = '0' and s_gav_sr(64) = '1' then k_first <= '0'; end if;
            if k_first = '1' then v_age := "1111";
            elsif p65_cls /= kb_q2(9 downto 4) then v_age := "0000";
            elsif kb_q2(3 downto 0) = "1111" then v_age := "1111";
            else v_age := unsigned(kb_q2(3 downto 0)) + 1; end if;
            kb_wd <= p65_cls & std_logic_vector(v_age);
            kb_wa <= kxw; kb_we <= s_gav_sr(63);
            if s_gav_sr(63) = '1' then kxw <= kxw + 1; else kxw <= (others => '0'); end if;
            if s_gav_sr(64) = '0' then v_dh := "1111";
            elsif p65_cls /= p66_cls then v_dh := "0000";
            elsif p66_dh = "1111" then v_dh := "1111";
            else v_dh := p66_dh + 1; end if;
            p66_dh <= v_dh; p66_dv <= v_age;
            dst_a <= m_tcls & p66_dh & p66_dv;

            -- 68 -> 69: the hub, the lantern and its vignette from the radius
            v_im := im_acc(14 downto 4);
            if v_im < m_hub then p69_hub <= '1'; else p69_hub <= '0'; end if;
            if v_im < 836 then p69_lan <= '1'; else p69_lan <= '0'; end if;
            if c_lant = '1' and v_im(10) = '0' then p69_vq <= C_CT_VIG(to_integer(v_im(9 downto 3)));
            else p69_vq <= (others => '0'); end if;
            -- 69: the paint (fabric copy), the ink
            p69_col <= col_q;
            if c_bold = '1' then p69_ink <= dst_q(1); else p69_ink <= dst_q(0); end if;
            -- 70: Y U V; Glow's leading = the colour at 3/8 (64 + 3/8 (y - 64), 512 + 3/8 (u - 512))
            v_y := unsigned(p69_col(31 downto 22)); v_u10 := unsigned(p69_col(21 downto 12));
            v_v10 := unsigned(p69_col(11 downto 2));
            p70_y <= v_y; p70_u <= v_u10; p70_v <= v_v10;
            v_3 := resize(v_y, 12) + shift_left(resize(v_y, 12), 1);
            p70_y3 <= resize(v_3(11 downto 3), 10) + 40;
            v_3 := resize(v_u10, 12) + shift_left(resize(v_u10, 12), 1);
            p70_u3 <= resize(v_3(11 downto 3), 10) + 320;
            v_3 := resize(v_v10, 12) + shift_left(resize(v_v10, 12), 1);
            p70_v3 <= resize(v_3(11 downto 3), 10) + 320;
            p70_k <= p69_ink or p69_hub;
            p70_out <= c_lant and not p69_lan;
            p70_vq <= p69_vq;
            -- 71: select (paint, leading, outside the lantern); the vignette's terms x + k vq and x vq (two partials)
            if p70_out = '1' then
                v_xy := to_unsigned(64, 10); v_xu := to_unsigned(512, 10); v_xv := to_unsigned(512, 10);
            elsif p70_k = '1' then
                if c_glow = '1' then v_xy := p70_y3; v_xu := p70_u3; v_xv := p70_v3;
                else v_xy := to_unsigned(79, 10); v_xu := to_unsigned(514, 10); v_xv := to_unsigned(513, 10); end if;
            else
                v_xy := p70_y; v_xu := p70_u; v_xv := p70_v;
            end if;
            -- luma: y + 2 vq - y vq / 32 (vq in 32nds); chroma: u + 64 a - u a / 8 (a = vq / 4: eighths)
            p71_xy <= resize(v_xy, 11) + resize(p70_vq & '0', 11);
            p71_ay <= f_pp(v_xy(9 downto 2), p70_vq(1 downto 0), 0);
            p71_by <= f_pp(v_xy(9 downto 2), p70_vq(3 downto 2), 2);
            p71_xu <= resize(v_xu, 11) + resize(p70_vq(3 downto 2) & "000000", 11);
            p71_xv <= resize(v_xv, 11) + resize(p70_vq(3 downto 2) & "000000", 11);
            case p70_vq(3 downto 2) is
                when "00"   => p71_mu <= (others => '0'); p71_mv <= (others => '0');
                when "01"   => p71_mu <= '0' & v_xu(9 downto 3); p71_mv <= '0' & v_xv(9 downto 3);
                when others => p71_mu <= v_xu(9 downto 2); p71_mv <= v_xv(9 downto 2);
            end case;
            -- 72: the luma partials' sum; chroma done
            p72_sy <= p71_ay + p71_by; p72_xy <= p71_xy;
            v_11 := p71_xu - resize(p71_mu, 11); p72_u <= v_11(9 downto 0);
            v_11 := p71_xv - resize(p71_mv, 11); p72_v <= v_11(9 downto 0);
            -- 73 (= C_CO): the colour out; neutral outside the generated avid (the output filters' input)
            v_11 := p72_xy - resize(p72_sy(11 downto 3), 11);
            if s_gav_sr(C_CO - 3) = '1' then
                s_yc <= v_11(9 downto 0); s_uc <= p72_u; s_vc <= p72_v;
            else
                s_yc <= to_unsigned(64, 10); s_uc <= to_unsigned(512, 10); s_vc <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output filter store (the box input 8 pixels back) and conditioning: U and V through one
    -- [1 2 2 2 2 2 2 2 1]/16 box (two adjacent 8-sums, with the per-line resync), Y through [1 2 1]/4 about the
    -- box's centre (4 pixels back), luma 13/16, the blanking gate
    ---------------------------------------------------------------------------
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= da(to_integer(s_dr));
            da(to_integer(s_dp)) <= std_logic_vector(s_uc(9 downto 2)) & std_logic_vector(s_vc(9 downto 2));
            s_fa <= s_qa;
        end if;
    end process p_dl;

    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_bah <= s_bah(6 downto 0) & s_gav_sr(C_CO - 2);
            -- the box adds and drops the same 8-bit chroma (x 4): a 10-bit add against an 8-bit drop would drift
            if s_bah = "00000000" then
                s_bau <= to_unsigned(3584, 13) + (s_uc(9 downto 2) & "00");
                s_bav <= to_unsigned(3584, 13) + (s_vc(9 downto 2) & "00");
            else
                s_bau <= s_bau + (s_uc(9 downto 2) & "00") - shift_left(resize(unsigned(s_fa(15 downto 8)), 10), 2);
                s_bav <= s_bav + (s_vc(9 downto 2) & "00") - shift_left(resize(unsigned(s_fa(7 downto 0)), 10), 2);
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_sc := resize(s_bau, 14) + s_baud; s_u81 <= v_sc(13 downto 4);
            v_sc := resize(s_bav, 14) + s_bavd; s_v81 <= v_sc(13 downto 4);
            s_yd(1) <= s_yc;
            for i in 2 to 6 loop s_yd(i) <= s_yd(i - 1); end loop;
            v_y := resize(s_yd(4), 12) + shift_left(resize(s_yd(5), 12), 1) + resize(s_yd(6), 12);
            s_y81 <= v_y(11 downto 2);
            if s_y81 > 64 then v_dl := s_y81 - 64; else v_dl := (others => '0'); end if;
            s_y82 <= s_y81 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u82 <= s_u81; s_v82 <= s_v81;
            if s_gav_sr(C_LAT + 2) = '1' then
                s_yo <= s_y82; s_uo <= s_u82; s_vo <= s_v82;
            else
                s_yo <= to_unsigned(64, 10); s_uo <= to_unsigned(512, 10); s_vo <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_yo);
    data_out.u       <= std_logic_vector(s_uo);
    data_out.v       <= std_logic_vector(s_vo);
    data_out.hsync_n <= s_sy(C_SO)(0);
    data_out.vsync_n <= s_sy(C_SO)(1);
    data_out.field_n <= s_sy(C_SO)(2);
    data_out.avid    <= s_gav_sr(C_LAT + 3);    -- the window 4 pixels on: the filters' centre is 4 back

end architecture chromatrope;
