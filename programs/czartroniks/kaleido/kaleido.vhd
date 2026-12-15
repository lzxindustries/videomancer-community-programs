-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Kaleido v0.1.0 -- Straightedge.  David Brewster's kaleidoscope (1816): mirrors at 180 / N degrees fold a tumble
-- of glass into a 2N-fold mandala; the three-mirror kaleidoscope's triangular chamber repeats into a tiling.
-- Inside the chamber three families of crisp parallel bars (glass) cross; the tone is their stepped sum.  Every
-- edge is a straight line: in each wedge (or triangle) every family is one affine function of the pixel, run as a
-- DDA; the wedge picks which.  Luma only (U = V = 512).
--
--   Rosette: a bank of B DDAs (B = N, or 2N for odd N) along the mirror normals; the count of the bank's
--            non-negative values (and DDA 0's sign) gives the wedge, and so the slot j = 2 h + s and sign of
--            every family: family k slot j runs  F = p . e(th0 + h 2 pi / N +- phi k) / period k  (24 bit = 1).
--   Lattice: bank DDAs 0 .. 2 are the chamber's line forms (one lattice period = 2^25).  45-45-90: the two
--            reflection parities and the anti-diagonal; 60-60-60: thirds, up / down, the labelling rotation;
--            30-60-90: up / down and the sort of the three edge distances.  Family slots are integer
--            combinations of the line forms (the bars are commensurate with the lattice).
--   family k:  x = +-F + drift phase (16 bit), Fine doubles it (lines at the bar edges); xa = x >> (AA shift);
--              coverage = clamp(xa + hw + 1/2) - clamp(xa - hw + 1/2) over 16 levels
--   tone:      a table of (camera level q, S = the summed coverage) written by the engine: Grey = the stepped
--              sum (1, 2, 3 bars: black .. white), Ink = its parity, Fine = lines as films; the camera lifts
--              the tone toward white by its block level (a flat tone step per 32 x 32 virtual px block)
--
--   K1  X        the mandala's centre (Lattice: pan), +-640 virtual px          (glided)
--   K2  Y        +-360 virtual px                                              (glided)
--   K3  Scale    bar pitch 60 .. 240 .. 960 virtual px (Lattice: the chamber)  (glided)
--   K4  Mirrors  N = 1, 2, 3, 4, 6, 8 (2 .. 16-fold); Lattice: 45-45-90, 60-60-60, 30-60-90 (pairs of steps)
--   K5  Drift    the glass tumbles: each family turns and slides (1, -3/4, 2/3), the mirrors turn (-1/16);
--                Hypnos SPEED, still within +-24 counts of the centre, 2^-12 .. 2^-4 cycle per field
--   K6  Camera   the block level's tone lift, 0 .. 75 % of the way to white   (glided)
--   S7  Glide    Off / On (1/16 of the gap per field; the speed 1/8)
--   S8  Form     Rosette / Lattice
--   S9  Tone     Grey / Ink
--   S10 Weight   Bold (bars) / Fine (2-px lines at the bar edges)
--   S11 Source   Video / Osc
--   P12 TUMBLE   0 % one family, 25 % two, 50 % three (default); 50 .. 100 % families 1 and 2 squeeze to
--                0.45 / 0.35 of their pitch (Lattice: the chamber shrinks to half): small crystalline facets
--
-- Sections (the integer model mirrors each one; the per-field
-- arithmetic is kaleido.py's microprogram, emulated by the model):
--   [A] TIMING            timing-ID steps, vblank zone, width, generated avid, sync delay
--   [B] CONTROLS          switches, the Mirrors steps (hysteresis)
--   [C] FIELD ENGINE      Hardline flute's microcoded engine: holds, glides, drift, sin / cos, every DDA's step,
--                         wrap and seed, the family constants, the tone table
--   [E] DDAS              8 bank + 24 family accumulators, the table loader
--   [R] REGION            5 stages from the bank (which runs 5 pixels ahead) to the family slot and sign
--   [F] FAMILIES          slot select, +- and phase, AA shift, two edges, coverage; the sum; the tone table
--   [D] SOURCE / CAMERA   luma or Osc -> exact 32 x 32 virtual-px block sums -> vertical one-pole -> 2-bit level
--   [O] OUTPUT            luma [1 2 1] / 4, 13/16 toward black, blanking gate
--
-- Timing: T = the g_start clock.  The bank holds DDA column i at T + 1 + i, the families at T + 6 + i; the
-- region (slot, sign) of column i is registered at T + 6 + i; the luma at T + 15 + i.  Output column j is the
-- [1 2 1] filter centred on DDA column j + 1.  One latency (20) in every mode.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.kaleido_pkg.all;
use work.all;

architecture kaleido of program_top is
    -- Labelled knobs at program load: the firmware writes a labelled default as its label number
    -- (0 .. N-1), while a turned knob or a preset writes a 0 .. 1023 position.  A value under N is taken
    -- as the label number and replaced by the middle of that label's zone, (2k + 1) x 512 / N, so the
    -- program opens on the default the screen shows.
    function f_lbl6(v : unsigned(9 downto 0)) return unsigned is
    begin
        if v < 6 then
            case to_integer(v(2 downto 0)) is
                when 0  => return to_unsigned(85, 10);
                when 1  => return to_unsigned(256, 10);
                when 2  => return to_unsigned(426, 10);
                when 3  => return to_unsigned(597, 10);
                when 4  => return to_unsigned(768, 10);
                when others => return to_unsigned(938, 10);
            end case;
        end if;
        return v;
    end function;
    signal s_lbl3 : unsigned(9 downto 0) := (others => '0');   -- K4, label number -> zone middle
    constant C_LAT  : integer := 20;   -- = processing_delay_clks
    constant C_NEXT : integer := 8;    -- DDA steps per line = width + C_NEXT (kaleido.py NEXTRA)
    constant C_LEAD : integer := 5;    -- the bank's window starts this many clocks before the families'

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
    -- x step in h (half virtual px) per pixel: 1080 = 2, 720p = 3, SD = 4
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- interlaced modes (field lines are two pixels tall): 480i, 576i, 1080i
    function f_il(t : std_logic_vector(3 downto 0)) return std_logic is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8 | 1 | 2 | 10 => return '1';
            when others             => return '0';
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- a sample times a weight 0 .. 4
    function f_mulw(l : unsigned(7 downto 0); w : unsigned(2 downto 0)) return unsigned is
        variable a, b : unsigned(10 downto 0);
    begin
        if w(2) = '1' then a := resize(l & "00", 11);
        elsif w(1) = '1' then a := resize(l & '0', 11);
        else a := (others => '0'); end if;
        if w(0) = '1' then b := resize(l, 11); else b := (others => '0'); end if;
        return a + b;
    end function;
    -- clamp a signed edge value to 0 .. 16
    function f_cl16(v : signed(15 downto 0)) return unsigned is
    begin
        if v(15) = '1' then return to_unsigned(0, 5);
        elsif v(14 downto 4) /= "00000000000" then return to_unsigned(16, 5);
        else return '0' & unsigned(v(3 downto 0)); end if;
    end function;
    -- clamp(e >> s, 0, 16): e < 0 -> 0; any bit of e at or above s + 4 -> 16; else bits s + 3 .. s
    function f_clsh(e : signed(14 downto 0); s : unsigned(3 downto 0); m : unsigned(13 downto 0)) return unsigned is
        variable v : unsigned(13 downto 0);
    begin
        v := unsigned(e(13 downto 0));
        if e(14) = '1' then return to_unsigned(0, 5);
        elsif (v and m) /= 0 then return to_unsigned(16, 5);
        else
            case to_integer(s) is
                when 0      => return '0' & v(3 downto 0);
                when 1      => return '0' & v(4 downto 1);
                when 2      => return '0' & v(5 downto 2);
                when 3      => return '0' & v(6 downto 3);
                when 4      => return '0' & v(7 downto 4);
                when 5      => return '0' & v(8 downto 5);
                when 6      => return '0' & v(9 downto 6);
                when 7      => return '0' & v(10 downto 7);
                when 8      => return '0' & v(11 downto 8);
                when others => return '0' & v(12 downto 9);
            end case;
        end if;
    end function;
    -- the bank's mask of B DDAs for a K4 step (B = 2, 2, 6, 4, 6, 8)
    function f_bmask(nz : unsigned(2 downto 0)) return std_logic_vector is
    begin
        case to_integer(nz) is
            when 0 | 1  => return "00000011";
            when 2 | 4  => return "00111111";
            when 3      => return "00001111";
            when others => return "11111111";
        end case;
    end function;
    -- Lattice 45: (sx, sy, swap) -> slot | sign << 3
    function f_l45(c : std_logic_vector(2 downto 0)) return unsigned is
    begin
        case c is
            when "000"  => return "0000";
            when "001"  => return "1010";
            when "010"  => return "0001";
            when "011"  => return "1011";
            when "100"  => return "1001";
            when "101"  => return "0011";
            when "110"  => return "1000";
            when others => return "0010";
        end case;
    end function;
    -- hex: ordered pair (a, b) -> slot: (0,1) 0, (1,2) 1, (2,0) 2, (1,0) 3, (2,1) 4, (0,2) 5
    function f_pair(a, b : unsigned(1 downto 0)) return unsigned is
    begin
        if a = 0 then
            if b = 1 then return "000"; else return "101"; end if;
        elsif a = 1 then
            if b = 2 then return "001"; else return "011"; end if;
        else
            if b = 0 then return "010"; else return "100"; end if;
        end if;
    end function;

    attribute no_rw_check : boolean;

    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ilr, s_il : std_logic := '0';
    signal s_ush  : unsigned(1 downto 0) := "00";
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_bank : std_logic := '0';                              -- the bank being written this field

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

    -- [B] switches, the Mirrors steps
    signal s_glide : std_logic := '1';
    signal s_lat, s_ink, s_fine, s_src : std_logic := '0';
    signal s_zn : unsigned(2 downto 0) := to_unsigned(4, 3);
    signal z_v6 : unsigned(12 downto 0) := to_unsigned(4608, 13);
    signal z_up, z_dn : std_logic := '0';

    -- [C] the per-field engine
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
    signal rf_ram : t_c_kl_rfi := C_KL_RFI;
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_q  : std_logic_vector(31 downto 0) := (others => '0');
    signal e_run : std_logic := '0';
    signal e_ph  : unsigned(1 downto 0) := "11";
    signal e_pc, e_lr : unsigned(10 downto 0) := (others => '0');
    signal e_ir  : std_logic_vector(15 downto 0) := x"F001";      -- the microprogram ROM's output register
    signal e_irf : std_logic_vector(15 downto 0) := x"F001";      -- its fabric copy
    signal x_mul, x_shr, x_halt, x_out, x_st : std_logic := '0';
    signal x_gate, x_subr, x_shift, x_cz : std_logic := '0';
    signal e_acc, e_b : signed(36 downto 0) := (others => '0');
    signal e_cnt : unsigned(4 downto 0) := (others => '0');
    signal e_out : std_logic;
    signal w_in  : unsigned(15 downto 0);
    signal r_ex_a : unsigned(9 downto 0) := (others => '0');
    signal r_ex_q : unsigned(15 downto 0) := (others => '0');

    -- [C][E] the DDA table: words 0 .. 63 (DDAs 0 .. 15) in RAM A, 64 .. 127 (DDAs 16 .. 31) in RAM B, two
    -- banks each; the engine writes bank s_bank, the loader reads the other, both RAMs at once
    type t_dt is array (0 to 127) of std_logic_vector(31 downto 0);
    signal dta_ram, dtb_ram : t_dt := (others => (others => '0'));
    attribute no_rw_check of dta_ram : signal is true;
    attribute no_rw_check of dtb_ram : signal is true;
    signal dta_q, dtb_q, dt_wd : std_logic_vector(31 downto 0) := (others => '0');
    signal dt_ra : unsigned(5 downto 0) := (others => '0');
    signal dt_wa : unsigned(6 downto 0) := (others => '0');
    signal dt_we, dta_we, dtb_we : std_logic := '0';
    signal f_hi : std_logic := '0';

    -- [C][F] the tone table: two banks of 512 (camera level x summed coverage -> luma)
    type t_tn is array (0 to 1023) of unsigned(9 downto 0);
    signal tn_ram : t_tn := (others => to_unsigned(64, 10));
    attribute no_rw_check of tn_ram : signal is true;
    signal tn_q : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal tn_wd : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal tn_wa, tn_ra : unsigned(8 downto 0) := (others => '0');
    signal tn_we : std_logic := '0';

    -- [E] the field's constants (from the table, at the zone start)
    signal c_nz  : unsigned(2 downto 0) := to_unsigned(4, 3);
    signal c_fine, c_latf : std_logic := '0';
    signal c_ch  : unsigned(1 downto 0) := (others => '0');
    signal c_hwm : unsigned(4 downto 0) := (others => '0');
    type t_u4x3 is array (0 to 2) of unsigned(3 downto 0);
    signal c_s   : t_u4x3 := (others => to_unsigned(3, 4));       -- the AA shift - 10 (0 .. 9)
    type t_s15x3 is array (0 to 2) of signed(14 downto 0);
    signal c_h1, c_h2 : t_s15x3 := (others => (others => '0'));    -- (hw + 8) << s, (hw - 8) << s
    type t_u14x3 is array (0 to 2) of unsigned(13 downto 0);
    signal c_ph  : t_u14x3 := (others => (others => '0'));
    signal c_msk : t_u14x3 := (others => (others => '0'));         -- bits >= s + 4: the clamp's saturation
    signal f_run, f_v1, f_v2 : std_logic := '0';
    signal f_t, f_i1, f_i2 : unsigned(3 downto 0) := (others => '0');

    -- [E] DDAs and their loader
    type t_s25x8 is array (0 to 7) of signed(24 downto 0);
    signal cb_inc, cb_acc : t_s25x8 := (others => (others => '0'));
    type t_s24x24 is array (0 to 23) of signed(23 downto 0);
    signal cf_inc, cf_acc : t_s24x24 := (others => (others => '0'));
    signal ca_ld, ca_en : std_logic_vector(31 downto 0) := (others => '0');
    signal ca_rst : std_logic := '0';
    signal l_kick, l_run : std_logic := '0';
    signal l_t : unsigned(4 downto 0) := (others => '0');
    signal l_seed : std_logic := '0';
    signal l_v1, l_v2, l_o1, l_o2 : std_logic := '0';
    signal l_c1, l_c2 : unsigned(4 downto 0) := (others => '0');
    signal b_runb, b_end : std_logic := '0';
    signal b_cnt, b_mm1 : unsigned(11 downto 0) := (others => '0');
    signal r_run : std_logic_vector(0 to 15) := (others => '0');   -- r_run(k) = the bank's window delayed k + 1
    signal b_runf : std_logic;

    -- [R] region pipeline
    signal r1_c  : unsigned(3 downto 0) := (others => '0');
    signal r1_s0 : std_logic := '0';
    signal r2_ra : unsigned(7 downto 0) := (others => '0');
    signal r3_ro, r4_ro, r4_45, r4_60 : unsigned(3 downto 0) := (others => '0');
    signal r1_x, r1_y : unsigned(13 downto 0) := (others => '0');
    signal r1_sx, r1_sy, r2_sx, r2_sy, r2_sw : std_logic := '0';
    signal r3_45 : unsigned(3 downto 0) := (others => '0');
    signal r1_v, r2_f, r3_f, r4_d : t_u14x3 := (others => (others => '0'));
    type t_u2x3 is array (0 to 2) of unsigned(1 downto 0);
    signal r1_t : t_u2x3 := (others => (others => '0'));
    signal r2_r, r3_r : unsigned(1 downto 0) := (others => '0');
    signal r3_up, r4_up : std_logic := '0';
    signal r5_j : unsigned(2 downto 0) := (others => '0');
    signal r5_sg : std_logic := '0';

    -- [F] families
    type t_u14x3b is array (0 to 2) of unsigned(13 downto 0);
    signal p1_f, p2_x : t_u14x3b := (others => (others => '0'));
    signal p1_sg : std_logic := '0';
    type t_s15x3b is array (0 to 2) of signed(14 downto 0);
    signal p3_e1, p3_e2 : t_s15x3b := (others => (others => '0'));
    type t_u5x3b is array (0 to 2) of unsigned(4 downto 0);
    signal p4_c1, p4_c2, p5_cv, p6_cv : t_u5x3b := (others => (others => '0'));

    -- [D] source field
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_sl  : unsigned(7 downto 0) := (others => '0');
    signal s_sv, s_fl, s_seen : std_logic := '0';
    signal w_ph  : unsigned(5 downto 0) := (others => '0');
    signal w_l   : unsigned(7 downto 0) := (others => '0');
    signal w_wa, w_wb : unsigned(2 downto 0) := (others => '0');
    signal w_cy, w_v1, w_cy2, w_v2, w_dv, w_v4, w_v5 : std_logic := '0';
    signal w_pa, w_pb : unsigned(10 downto 0) := (others => '0');
    signal w_acc, w_dump, w_dd, w_qd, w_qn : unsigned(13 downto 0) := (others => '0');
    signal w_col, w_dcol, w_c4, w_c5 : unsigned(5 downto 0) := (others => '0');
    signal w_diff : signed(14 downto 0) := (others => '0');
    type t_iq is array (0 to 63) of unsigned(15 downto 0);
    signal iq_ram : t_iq := (others => (others => '0'));
    attribute no_rw_check of iq_ram : signal is true;
    signal iq_q, iq_f : unsigned(15 downto 0) := (others => '0');
    signal iq_we : std_logic := '0';
    -- [D] camera grid: 2 banks x 34 rows x 60 blocks of 2-bit levels
    signal r_vy : unsigned(12 downto 0) := (others => '0');
    signal r_rb : unsigned(10 downto 0) := (others => '0');        -- the line's block row x 60
    signal r_first : std_logic := '1';
    signal cm_ph : unsigned(5 downto 0) := (others => '0');
    signal cm_col : unsigned(5 downto 0) := (others => '0');
    signal cm_d : std_logic := '0';
    type t_gr is array (0 to 4095) of unsigned(1 downto 0);
    signal gr_ram : t_gr := (others => (others => '0'));
    attribute no_rw_check of gr_ram : signal is true;
    signal gr_ra, gr_wa : unsigned(11 downto 0) := (others => '0');
    signal gr_q, gr_f, gr_wd : unsigned(1 downto 0) := (others => '0');
    signal gr_we : std_logic := '0';

    -- [O] output conditioning
    signal s_y23, s_yd1, s_yd2, s_yb : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_ya : unsigned(11 downto 0) := (others => '0');
    signal s_y26, s_y27, s_y28 : unsigned(9 downto 0) := to_unsigned(64, 10);

begin

    p_lbl : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl3 <= f_lbl6(unsigned(registers_in(3)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q <= C_KL_TAB(to_integer(r_ex_a));
        end if;
    end process p_rom;

    dta_we <= dt_we and not dt_wa(6);
    dtb_we <= dt_we and dt_wa(6);
    p_dtaram : process(clk)
    begin
        if rising_edge(clk) then
            dta_q <= dta_ram(to_integer((not s_bank) & dt_ra));
            if dta_we = '1' then dta_ram(to_integer(s_bank & dt_wa(5 downto 0))) <= dt_wd; end if;
        end if;
    end process p_dtaram;
    p_dtbram : process(clk)
    begin
        if rising_edge(clk) then
            dtb_q <= dtb_ram(to_integer((not s_bank) & dt_ra));
            if dtb_we = '1' then dtb_ram(to_integer(s_bank & dt_wa(5 downto 0))) <= dt_wd; end if;
        end if;
    end process p_dtbram;

    p_tnram : process(clk)
    begin
        if rising_edge(clk) then
            tn_q <= tn_ram(to_integer((not s_bank) & tn_ra));
            if tn_we = '1' then tn_ram(to_integer(s_bank & tn_wa)) <= tn_wd; end if;
        end if;
    end process p_tnram;

    p_grram : process(clk)
    begin
        if rising_edge(clk) then
            gr_q <= gr_ram(to_integer(gr_ra));
            if gr_we = '1' then gr_ram(to_integer(gr_wa)) <= gr_wd; end if;
        end if;
    end process p_grram;

    p_iqram : process(clk)
    begin
        if rising_edge(clk) then
            iq_q <= iq_ram(to_integer(w_col));
            if iq_we = '1' then iq_ram(to_integer(w_c5)) <= resize(w_qn, 16); end if;
        end if;
    end process p_iqram;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] CONTROLS
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_lo, v_hi : unsigned(13 downto 0);
        variable v_vy  : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- [A] timing ID -> steps (decoded free-running)
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);
            s_ilr <= f_il(s_tid);

            -- [A] vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;

            -- [A] width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- [B] Mirrors: 6 steps; a step is left only 8 counts past its edge (the outer steps are entered from
            -- inside, so a knob resting at either end reaches them).  The comparison runs free; the latch is
            -- per field.
            v_k := s_lbl3;
            z_v6 <= (v_k & "000") - resize(v_k & '0', 13);
            v_lo := resize(s_zn & "0000000000", 14);
            v_hi := v_lo + 1072;
            if resize(z_v6, 14) >= v_hi then z_up <= '1'; else z_up <= '0'; end if;
            if resize(z_v6, 14) + 48 < v_lo then z_dn <= '1'; else z_dn <= '0'; end if;

            -- [A][B] per-field latches
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_bank  <= not s_bank;
                s_glide <= registers_in(6)(0);
                s_lat   <= registers_in(6)(1);
                s_ink   <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                s_il    <= s_ilr;
                if z_up = '1' or z_dn = '1' then s_zn <= z_v6(12 downto 10); end if;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
                if s_xsr = 2 then s_ush <= '0' & s_ilr;
                elsif s_ilr = '1' then s_ush <= "10";
                else s_ush <= "01"; end if;
            end if;
            g_wm1 <= s_w - 1;
            b_mm1 <= s_w + (C_NEXT - 1);
            s_oys <= resize(shift_right(resize(s_ys, 19) * to_unsigned(121, 7), 8), 10);

            -- [D] the line's block row (x 60): 32 virtual lines per row
            if s_zone = '1' then
                r_vy <= (others => '0'); r_rb <= (others => '0'); r_first <= '1';
            elsif g_start = '1' then
                if r_first = '1' then
                    r_first <= '0';
                else
                    v_vy := ('0' & r_vy) + resize(s_ys, 14);
                    r_vy <= v_vy(12 downto 0);
                    if v_vy(13) = '1' then r_rb <= r_rb + 60; end if;
                end if;
            end if;

            -- [A] sync delay and generated-avid shift registers (field_n is tied high by the core on every input,
            -- so it only gets a register)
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
    -- [C] THE PER-FIELD ENGINE (Hardline flute's, as windrose).  Started at every zone start from address 0
    -- (so a stalled or garbled run cannot outlive a field); three clocks per micro-op (register-file read,
    -- operand, execute), serial multiply (18 steps) and shift.  ACC = 37 bits; MUL = ACC(17:0) x operand(17:0),
    -- both signed.  The microprogram (kaleido.py) writes the DDA table and the tone table, bank s_bank, while
    -- the other banks are being drawn.
    ---------------------------------------------------------------------------
    with e_irf(3 downto 0) select w_in <=
        resize(unsigned(s_tid), 16) when x"8",
        resize(s_xs, 16)            when x"9",
        "000000000000000" & s_il    when x"A",
        r_ex_q                      when x"B",
        resize(s_w, 16)             when x"C",
        resize(s_zn, 16)            when x"D",
        (others => '0')             when x"E",
        (others => '0')             when x"F",
        resize(unsigned(registers_in(to_integer(unsigned(e_irf(2 downto 0))))), 16) when others;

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
                    when "11" =>                          -- fetch (first micro-op)
                        v_fetch := '1';
                        e_ph <= "00";
                    when "00" =>                          -- register-file read
                        e_irf <= e_ir;
                        e_ph <= "01";
                    when "01" =>                          -- operand, accumulator clear, next address
                        case v_op is
                            when OP_LD | OP_ADD | OP_SUB => e_b <= resize(signed(rf_q), 37);
                            when OP_LDI | OP_ADDI | OP_SUBI => e_b <= resize(signed(v_arg), 37);
                            when OP_IN   => e_b <= signed(resize(w_in, 37));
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
                            when "010"  => v_cond := s_lat;
                            when "011"  => v_cond := s_ink;
                            when "100"  => v_cond := s_fine;
                            when others => v_cond := s_glide;
                        end case;
                        v_cond := v_cond xor v_arg(3);
                        if v_op = OP_SKIP and v_cond = '1' then e_pc <= e_pc + 2;
                        elsif v_op = OP_JMP then e_pc <= unsigned(v_arg(10 downto 0));
                        elsif v_op = OP_CALL then e_pc <= unsigned(v_arg(10 downto 0)); e_lr <= e_pc + 1;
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
                    when others =>                        -- execute (the adder sees registers only)
                        v_shift := x_shift; v_last := '1';
                        if x_gate = '0' then v_bx := (others => '0');
                        elsif x_subr = '1' then v_bx := not e_b;
                        else v_bx := e_b; end if;
                        v_t := (e_acc & '1') + (v_bx & (x_subr and x_gate));
                        v_sum := v_t(37 downto 1);
                        if x_mul = '1' or x_shr = '1' then
                            if x_cz = '0' then v_last := '0'; end if;
                            e_cnt <= e_cnt - 1;
                            if e_cnt = 1 then x_cz <= '1'; x_subr <= x_mul; end if;   -- the next step is the last
                            if x_mul = '1' then x_gate <= v_sum(1); end if;           -- the next multiplier bit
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
                e_ir <= C_KL_UC(to_integer(e_pc));
            end if;

            -- the engine's outputs: the table ROM's address, the DDA table's and the tone table's writes
            dt_we <= '0'; tn_we <= '0';
            if dt_we = '1' then dt_wa <= dt_wa + 1; end if;
            if tn_we = '1' then tn_wa <= tn_wa + 1; end if;
            if e_out = '1' then
                case e_irf(2 downto 0) is
                    when "000"  => r_ex_a <= unsigned(e_acc(9 downto 0));
                    when "001"  => dt_wa <= unsigned(e_acc(6 downto 0));
                    when "010"  => dt_wd <= std_logic_vector(e_acc(31 downto 0)); dt_we <= '1';
                    when "011"  => tn_wa <= unsigned(e_acc(8 downto 0));
                    when others => tn_wd <= unsigned(e_acc(9 downto 0)); tn_we <= '1';
                end case;
            end if;
        end if;
    end process p_eng;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked start 3/4 clocks after the source's avid rise, field-latched width)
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
    -- [E] DDAS.  32 accumulators (bank 25 bit, families 24 bit), each with its own increment register: the
    -- pixel step on every clock of its line window (width + 8 steps; the bank's starts 5 clocks earlier), then
    -- one add of the line wrap parked in the same register, so the adder has no input mux.  The zone start
    -- loads the field's constants and seeds every accumulator from the bank the engine finished during the
    -- field before.
    ---------------------------------------------------------------------------
    b_runf <= r_run(C_LEAD - 1);

    p_load : process(clk)
        variable v_q : std_logic_vector(31 downto 0);
    begin
        if rising_edge(clk) then
            -- the bank's line window (from the clock after g_start); the families' is it delayed C_LEAD
            b_end <= '0';
            if g_start = '1' then
                b_runb <= '1'; b_cnt <= (others => '0');
            elsif b_runb = '1' then
                b_cnt <= b_cnt + 1;
                if b_cnt = b_mm1 then b_runb <= '0'; end if;
            end if;
            r_run <= b_runb & r_run(0 to 14);
            if r_run(C_LEAD - 1) = '1' and r_run(C_LEAD - 2) = '0' then b_end <= '1'; end if;

            -- the zone start: ten constants words, then the seeds
            if s_zgo = '1' then
                f_run <= '1'; f_t <= (others => '0');
            elsif f_run = '1' then
                f_t <= f_t + 1;
                if f_t = 9 then f_run <= '0'; end if;
            end if;
            f_v1 <= f_run; f_i1 <= f_t; f_v2 <= f_v1; f_i2 <= f_i1;
            l_kick <= '0';
            if f_v2 = '1' then
                if f_i2 < 4 then v_q := dta_q; else v_q := dtb_q; end if;
                case to_integer(f_i2) is
                    when 0 =>
                        c_nz <= unsigned(v_q(2 downto 0)); c_fine <= v_q(4); c_latf <= v_q(5);
                        c_ch <= unsigned(v_q(7 downto 6)); c_hwm <= unsigned(v_q(12 downto 8));
                    when 1 =>  c_s(0) <= unsigned(v_q(3 downto 0)); c_h1(0) <= signed(v_q(18 downto 4));
                    when 4 =>  c_s(1) <= unsigned(v_q(3 downto 0)); c_h1(1) <= signed(v_q(18 downto 4));
                    when 7 =>  c_s(2) <= unsigned(v_q(3 downto 0)); c_h1(2) <= signed(v_q(18 downto 4));
                    when 2 =>  c_ph(0) <= unsigned(v_q(23 downto 10));
                    when 5 =>  c_ph(1) <= unsigned(v_q(23 downto 10));
                    when 8 =>  c_ph(2) <= unsigned(v_q(23 downto 10));
                    when 3 =>  c_h2(0) <= signed(v_q(14 downto 0));
                    when 6 =>  c_h2(1) <= signed(v_q(14 downto 0));
                    when others => c_h2(2) <= signed(v_q(14 downto 0)); l_kick <= '1';
                end case;
            end if;

            -- the clamps' saturation masks (bits >= s + 4), decoded free-running from the field's shifts
            for k in 0 to 2 loop
                case to_integer(c_s(k)) is
                    when 0      => c_msk(k) <= "11111111110000";
                    when 1      => c_msk(k) <= "11111111100000";
                    when 2      => c_msk(k) <= "11111111000000";
                    when 3      => c_msk(k) <= "11111110000000";
                    when 4      => c_msk(k) <= "11111100000000";
                    when 5      => c_msk(k) <= "11111000000000";
                    when 6      => c_msk(k) <= "11110000000000";
                    when 7      => c_msk(k) <= "11100000000000";
                    when 8      => c_msk(k) <= "11000000000000";
                    when others => c_msk(k) <= "10000000000000";
                end case;
            end loop;

            -- loader: 32 clocks, two accumulators a clock (DDA d from RAM A, DDA 16 + d from RAM B, the bank
            -- first): (seed or wrap), (step)
            ca_rst <= l_kick;
            if l_kick = '1' then
                l_run <= '1'; l_t <= (others => '0'); l_seed <= '1';
            elsif b_end = '1' then
                l_run <= '1'; l_t <= (others => '0'); l_seed <= '0';
            elsif l_run = '1' then
                l_t <= l_t + 1;
                if l_t = 31 then l_run <= '0'; end if;
            end if;
            if f_run = '1' then
                case to_integer(f_t) is                       -- words 3, 35, 39, 43 (A); 67, 71, 75, 99, 103, 107 (B)
                    when 0      => dt_ra <= to_unsigned(3, 6);
                    when 1      => dt_ra <= to_unsigned(35, 6);
                    when 2      => dt_ra <= to_unsigned(39, 6);
                    when 3      => dt_ra <= to_unsigned(43, 6);
                    when 4      => dt_ra <= to_unsigned(3, 6);
                    when 5      => dt_ra <= to_unsigned(7, 6);
                    when 6      => dt_ra <= to_unsigned(11, 6);
                    when 7      => dt_ra <= to_unsigned(35, 6);
                    when 8      => dt_ra <= to_unsigned(39, 6);
                    when others => dt_ra <= to_unsigned(43, 6);
                end case;
            elsif l_t(0) = '1' then
                dt_ra <= l_t(4 downto 1) & "00";
            elsif l_seed = '1' then
                dt_ra <= l_t(4 downto 1) & "10";
            else
                dt_ra <= l_t(4 downto 1) & "01";
            end if;
            -- the words addressed now are in dta_q / dtb_q two clocks on: they go into the accumulators'
            -- increment registers then (ca_ld), and a wrap / seed word is added one clock after that (ca_en), on
            -- the same edge that puts the pixel step back
            l_v1 <= l_run; l_c1 <= '0' & l_t(4 downto 1); l_o1 <= l_t(0);
            l_v2 <= l_v1;  l_c2 <= l_c1;                  l_o2 <= l_o1;
            for k in 0 to 15 loop
                if l_v1 = '1' and l_c1 = k then ca_ld(k) <= '1'; ca_ld(k + 16) <= '1';
                else ca_ld(k) <= '0'; ca_ld(k + 16) <= '0'; end if;
                if l_v2 = '1' and l_o2 = '0' and l_c2 = k then ca_en(k) <= '1'; ca_en(k + 16) <= '1';
                else ca_en(k) <= '0'; ca_en(k + 16) <= '0'; end if;
            end loop;
        end if;
    end process p_load;

    g_bank : for d in 0 to 7 generate
        p_bdda : process(clk)
        begin
            if rising_edge(clk) then
                if ca_ld(d) = '1' then cb_inc(d) <= signed(dta_q(24 downto 0)); end if;
                if ca_rst = '1' then
                    cb_acc(d) <= (others => '0');
                elsif b_runb = '1' or ca_en(d) = '1' then
                    cb_acc(d) <= cb_acc(d) + cb_inc(d);
                end if;
            end if;
        end process p_bdda;
    end generate g_bank;

    g_fdda : for d in 0 to 23 generate
        p_fdda : process(clk)
        begin
            if rising_edge(clk) then
                if ca_ld(d + 8) = '1' then
                    if d < 8 then cf_inc(d) <= signed(dta_q(23 downto 0)); else cf_inc(d) <= signed(dtb_q(23 downto 0)); end if;
                end if;
                if ca_rst = '1' then
                    cf_acc(d) <= (others => '0');
                elsif b_runf = '1' or ca_en(d + 8) = '1' then
                    cf_acc(d) <= cf_acc(d) + cf_inc(d);
                end if;
            end if;
        end process p_fdda;
    end generate g_fdda;

    ---------------------------------------------------------------------------
    -- [R] REGION.  Bank column i at T + 1 + i (r0) -> slot and sign of column i at T + 6 + i (r5).
    --   Rosette: r1 how many of the B bank DDAs are >= 0 and DDA 0's sign; r2 the ROM address; r3 the ROM.
    --   45:      r1 the two folded coordinates (14 bit) and parities; r2 the anti-diagonal; r3 the table.
    --   60 / 30: r1 thirds; r2 positions within the third, the labelling rotation; r3 up / down; r4 the edge
    --            distances (60: the slot); r5 30: the sort (argmin, argmid) -> the slot.
    ---------------------------------------------------------------------------
    p_reg : process(clk)
        variable v_m : std_logic_vector(7 downto 0);
        variable v_c : unsigned(3 downto 0);
        variable v_s : unsigned(14 downto 0);
        variable v_u : unsigned(15 downto 0);
        variable v_r : unsigned(1 downto 0);
        variable v_a, v_b : unsigned(1 downto 0);
        variable c01, c12, c02 : boolean;
        variable v_j : unsigned(2 downto 0);
        variable v_k3 : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- rosette
            v_m := f_bmask(c_nz);
            v_c := (others => '0');
            for d in 0 to 7 loop
                if v_m(d) = '1' and cb_acc(d)(24) = '0' then v_c := v_c + 1; end if;
            end loop;
            r1_c <= v_c; r1_s0 <= not cb_acc(0)(24);
            r2_ra <= c_nz & r1_s0 & r1_c;
            r3_ro <= C_KL_RG(to_integer(r2_ra));
            r4_ro <= r3_ro;
            -- 45
            if cb_acc(0)(24) = '1' then r1_x <= not unsigned(cb_acc(0)(23 downto 10));
            else r1_x <= unsigned(cb_acc(0)(23 downto 10)); end if;
            if cb_acc(1)(24) = '1' then r1_y <= not unsigned(cb_acc(1)(23 downto 10));
            else r1_y <= unsigned(cb_acc(1)(23 downto 10)); end if;
            r1_sx <= cb_acc(0)(24); r1_sy <= cb_acc(1)(24);
            v_s := ('0' & r1_x) + ('0' & r1_y);
            r2_sw <= v_s(14); r2_sx <= r1_sx; r2_sy <= r1_sy;
            r3_45 <= f_l45(r2_sx & r2_sy & r2_sw);
            r4_45 <= r3_45;
            -- hex
            for d in 0 to 2 loop
                r1_v(d) <= unsigned(cb_acc(d)(24 downto 11));
                if unsigned(cb_acc(d)(24 downto 11)) >= 10922 then r1_t(d) <= "10";
                elsif unsigned(cb_acc(d)(24 downto 11)) >= 5461 then r1_t(d) <= "01";
                else r1_t(d) <= "00"; end if;
                if r1_t(d)(1) = '1' then v_k3 := to_unsigned(10922, 14);
                elsif r1_t(d)(0) = '1' then v_k3 := to_unsigned(5461, 14);
                else v_k3 := (others => '0'); end if;
                r2_f(d) <= r1_v(d) - v_k3;
            end loop;
            if r1_t(1) >= r1_t(0) then v_r := r1_t(1) - r1_t(0);             -- (t1 - t0) mod 3
            elsif r1_t(0) - r1_t(1) = 1 then v_r := "10";
            else v_r := "01"; end if;
            r2_r <= v_r;
            v_u := resize(r2_f(0), 16) + resize(r2_f(1), 16) + resize(r2_f(2), 16);
            if v_u < 8192 then r3_up <= '1'; else r3_up <= '0'; end if;
            r3_f <= r2_f; r3_r <= r2_r;
            r4_d <= r3_f;
            r4_up <= r3_up;
            if r3_up = '1' then
                r4_60 <= "0" & resize(r3_r, 3);
            else
                case r3_r is
                    when "00"   => r4_60 <= "1011";
                    when "01"   => r4_60 <= "1101";
                    when others => r4_60 <= "1100";
                end case;
            end if;
            -- r5: the region of this mode; 30: the sort
            -- (the edge distances are f in an up triangle and 5461 - f in a down one: compare f, reversed)
            if r4_up = '1' then
                c01 := r4_d(0) <= r4_d(1); c12 := r4_d(1) <= r4_d(2); c02 := r4_d(0) <= r4_d(2);
            else
                c01 := r4_d(0) >= r4_d(1); c12 := r4_d(1) >= r4_d(2); c02 := r4_d(0) >= r4_d(2);
            end if;
            if c01 and c02 then v_a := "00";
            elsif (not c01) and c12 then v_a := "01";
            else v_a := "10"; end if;
            case v_a is
                when "00"   => if c12 then v_b := "01"; else v_b := "10"; end if;
                when "01"   => if c02 then v_b := "00"; else v_b := "10"; end if;
                when others => if c01 then v_b := "00"; else v_b := "01"; end if;
            end case;
            v_j := f_pair(v_a, v_b);
            if c_latf = '0' then
                r5_j <= r4_ro(2 downto 0); r5_sg <= r4_ro(3);
            elsif c_ch = 0 then
                r5_j <= r4_45(2 downto 0); r5_sg <= r4_45(3);
            elsif c_ch = 1 then
                r5_j <= r4_60(2 downto 0); r5_sg <= r4_60(3);
            else
                r5_j <= v_j; r5_sg <= not r4_up;
            end if;
        end if;
    end process p_reg;

    ---------------------------------------------------------------------------
    -- [F] FAMILIES.  Column i: slot at T + 6 + i; p1 the slot's value (bits 23 .. 8); p2 +- and the drift
    -- phase; p3 Fine doubling, centring, the two edges against the pre-shifted half widths; p4 their clamps
    -- (clamp(e >> s): the AA shift is a bit select); p5 the coverage; p6 a register.
    ---------------------------------------------------------------------------
    g_fam : for k in 0 to 2 generate
        p_fam : process(clk)
            variable v_p : unsigned(13 downto 0);
            variable v_xc : signed(14 downto 0);
            variable v_b, v_r : unsigned(15 downto 0);
        begin
            if rising_edge(clk) then
                p1_f(k) <= unsigned(cf_acc(8 * k + to_integer(r5_j))(23 downto 10));
                -- phase +- F on one carry chain (the low column makes the carry-in)
                if p1_sg = '1' then v_b := '0' & (not p1_f(k)) & '1'; else v_b := '0' & p1_f(k) & '0'; end if;
                v_r := ('0' & c_ph(k) & '1') + v_b;
                p2_x(k) <= v_r(14 downto 1);
                if c_fine = '1' then v_p := p2_x(k)(12 downto 0) & '0'; else v_p := p2_x(k); end if;
                v_xc := resize(signed((not v_p(13)) & v_p(12 downto 0)), 15);
                p3_e1(k) <= v_xc + c_h1(k);
                p3_e2(k) <= v_xc - c_h2(k);
                p4_c1(k) <= f_clsh(p3_e1(k), c_s(k), c_msk(k));
                p4_c2(k) <= f_clsh(p3_e2(k), c_s(k), c_msk(k));
                p5_cv(k) <= p4_c1(k) - p4_c2(k);
                p6_cv(k) <= p5_cv(k);
            end if;
        end process p_fam;
    end generate g_fam;

    ---------------------------------------------------------------------------
    -- [F] the sum of the three coverages (column i at T + 12 + i), the tone table's address with the camera
    -- level, the luma (the table's register at T + 14 + i, its fabric copy at T + 15 + i)
    ---------------------------------------------------------------------------
    p_sum : process(clk)
        variable v_s : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            p1_sg <= r5_sg;
            -- the sum (column i at T + 12 + i), the tone table's address (with the camera level), the luma
            v_s := resize(p6_cv(0), 7) + resize(p6_cv(1), 7) + resize(p6_cv(2), 7);
            tn_ra <= gr_f & v_s;
            s_y23 <= tn_q;
        end if;
    end process p_sum;

    ---------------------------------------------------------------------------
    -- [D] SOURCE FIELD -> the camera grid (windrose's).  luma (or the Osc lattice x 4) -> exact block sums over
    -- 64 h (32 virtual px; a pixel that straddles a border is split by its h weights) -> a vertical one-pole per
    -- block column (1/16 per line at 1080p, 1/8 at 2-px units, 1/4 at 480i / 576i; loaded on the field's first
    -- line) -> the 2-bit level (42, 58, 74 % of white) -> grid bank s_bank, rewritten on every line so the row
    -- keeps its last line's value.  The read side: the block of output column i - 1, level at T + 12 + i.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_o : unsigned(7 downto 0);
        variable v_np : unsigned(6 downto 0);
        variable v_r : unsigned(2 downto 0);
        variable v_dq : signed(14 downto 0);
        variable v_n : signed(15 downto 0);
        variable v_cp : unsigned(6 downto 0);
        variable v_m : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- oscillator: 2-D triangle lattice, 640 x 540 virtual px, drifting
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);                                      -- ot * 128
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' and data_in.avid = '0' then   -- both phases restart from this field's drift
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5);    -- ot * 96
            end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s - shift_right(v_s, 3);

            -- the source sample: (luma >> 2) - 16, or the lattice x 4 about its middle (nearly two-level)
            v_l := unsigned(data_in.y(9 downto 2));
            if s_osum < 96 then v_o := (others => '0');
            elsif s_osum >= 160 then v_o := (others => '1');
            else v_o := (s_osum(5 downto 0) - 32) & "00"; end if;
            if s_src = '1' then s_sl <= v_o;
            elsif v_l > 16 then s_sl <= v_l - 16;
            else s_sl <= (others => '0'); end if;
            s_sv <= data_in.avid;

            -- the first line of a field loads the one-pole instead of stepping it
            if s_zone = '1' then
                s_fl <= '1'; s_seen <= '0';
            elsif w_v1 = '1' and w_v2 = '0' then
                if s_seen = '1' then s_fl <= '0'; end if;
                s_seen <= '1';
            end if;

            -- W1: the sample's weights in this block and the next
            if s_sv = '1' then
                v_np := ('0' & w_ph) + resize(s_xs, 7);
                w_ph <= v_np(5 downto 0);
                if v_np(6) = '1' then
                    v_r := v_np(2 downto 0);
                    w_cy <= '1'; w_wa <= s_xs - v_r; w_wb <= v_r;
                else
                    w_cy <= '0'; w_wa <= s_xs; w_wb <= (others => '0');
                end if;
            else
                w_ph <= (others => '0'); w_cy <= '0';
            end if;
            w_l <= s_sl; w_v1 <= s_sv;
            -- W2
            w_pa <= f_mulw(w_l, w_wa); w_pb <= f_mulw(w_l, w_wb);
            w_cy2 <= w_cy and w_v1; w_v2 <= w_v1;
            -- W3: the block sum
            w_dv <= '0';
            if w_v2 = '1' then
                if w_cy2 = '1' then
                    w_dump <= w_acc + resize(w_pa, 14); w_acc <= resize(w_pb, 14);
                    w_dv <= '1'; w_dcol <= w_col; w_col <= w_col + 1;
                else
                    w_acc <= w_acc + resize(w_pa, 14);
                end if;
            else
                w_acc <= (others => '0'); w_col <= (others => '0');
            end if;
            -- W4: the one-pole's state of that column (read while the block was summed)
            iq_f <= iq_q;
            w_diff <= signed(resize(w_dump, 15)) - signed(resize(iq_f(13 downto 0), 15));
            w_dd <= w_dump; w_qd <= iq_f(13 downto 0); w_v4 <= w_dv; w_c4 <= w_dcol;
            -- W5
            case s_ush is
                when "00"   => v_dq := shift_right(w_diff, 4);
                when "01"   => v_dq := shift_right(w_diff, 3);
                when others => v_dq := shift_right(w_diff, 2);
            end case;
            v_n := signed(resize(w_qd, 16)) + resize(v_dq, 16);
            if s_fl = '1' then w_qn <= w_dd; else w_qn <= unsigned(v_n(13 downto 0)); end if;
            iq_we <= w_v4; w_v5 <= w_v4; w_c5 <= w_c4;
            -- W6: the level of the block's mean
            v_m := w_qn(13 downto 6);
            if v_m >= 162 then gr_wd <= "11";
            elsif v_m >= 127 then gr_wd <= "10";
            elsif v_m >= 92 then gr_wd <= "01";
            else gr_wd <= "00"; end if;
            gr_we <= w_v5;
            gr_wa <= s_bank & (r_rb + resize(w_c5, 11));

            -- the read side: the block of output column i - 1 (DDA column i at T + 9 + i here)
            if r_run(C_LEAD + 2) = '1' then
                if cm_d = '0' then
                    cm_d <= '1';
                else
                    v_cp := ('0' & cm_ph) + resize(s_xs, 7);
                    cm_ph <= v_cp(5 downto 0);
                    if v_cp(6) = '1' then cm_col <= cm_col + 1; end if;
                end if;
            else
                cm_d <= '0'; cm_ph <= (others => '0'); cm_col <= (others => '0');
            end if;
            gr_ra <= (not s_bank) & (r_rb + resize(cm_col, 11));
            gr_f <= gr_q;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [O] OUTPUT CONDITIONING: luma [1 2 1]/4, luma 13/16 toward black, blanking gate.  Chroma is 512.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_yd1 <= s_y23; s_yd2 <= s_yd1;
            s_ya <= resize(s_y23, 12) + resize(s_yd2, 12) + 2;
            s_yb <= s_yd1;
            v_y := s_ya + shift_left(resize(s_yb, 12), 1);
            s_y26 <= v_y(11 downto 2);
            if s_y26 > 64 then v_dl := s_y26 - 64; else v_dl := (others => '0'); end if;
            s_y27 <= s_y26 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y28 <= s_y27;
            else
                s_y28 <= to_unsigned(64, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y28);
    data_out.u       <= std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(to_unsigned(512, 10));
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_q;
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture kaleido;
