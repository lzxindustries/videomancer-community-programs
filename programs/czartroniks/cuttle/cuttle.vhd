-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Cuttle v0.1.0 -- Patchbay: the camera on cuttlefish skin
--
-- Three jittered-grid dot generators are the chromatophore layers: small yellow sacs over orange-red over big
-- dark brown.  Brown: columns of cells at x = k c (+-c/4 jitter), each column with its own row phase, so a sac
-- (R <= 0.72 c) reaches only the two nearest columns and, in each, the two nearest rows: 4 radial evaluators.
-- Yellow / red: columns 0.84 c apart (+-c'/8 jitter), rows 1.35 c apart, so a sac reaches the two nearest columns
-- and only the nearest row in each: 2 evaluators.  One load pipeline is shared by the layers (a 4-phase round
-- robin, one cell per request; results are held and installed 15 clocks after the column trigger).  Each
-- evaluator steps d^2 with one adder and grades it: dense core, thin body, rim pile-up (Keyed: a flat disc).
-- A sac's radius is captured one row ahead at its column's centre from the activation there: the body mottle
-- (one value noise, folded per layer), the passing clouds (bands, or rings spiralling out of a point), the flash
-- wave and the camera (two one-poles along the line, aperture-corrected).  Colour is a dye in the log domain:
-- base (cream / iridophore film / leucophore spots) + pigment, one exp table per channel.  Geometry in real
-- pixels from K3 and the timing ID.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.cuttle_pkg.all;
use work.all;

architecture cuttle of program_top is
    constant C_T   : integer := 26;   -- trigger stage (the stage-T pixel counter)
    constant C_S   : integer := 37;   -- evaluator stage (a sac installs 11 + wait clocks after its trigger)
    constant C_D   : integer := 40;   -- layer densities
    constant C_F   : integer := 52;   -- compose output
    constant C_AVO : integer := 60;   -- output avid, level with the output filters' centre
    constant C_SYL : integer := 64;   -- sync latency = processing_delay_clks

    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- real-pixel rows per line, Q6
    function f_ypt(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(142, 9);
            when 4          => return to_unsigned(72, 9);
            when 8          => return to_unsigned(120, 9);
            when 12         => return to_unsigned(60, 9);
            when 1 | 2 | 10 => return to_unsigned(128, 9);
            when others     => return to_unsigned(64, 9);
        end case;
    end function;
    -- field period in 1/60 s, Q4 (real-time motion)
    function f_rate(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 8 | 12 | 5 | 1 => return to_unsigned(19, 6);
            when 7 | 13         => return to_unsigned(32, 6);
            when 11             => return to_unsigned(38, 6);
            when 3 | 9          => return to_unsigned(40, 6);
            when others         => return to_unsigned(16, 6);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    function f_phi(i : unsigned(5 downto 0)) return unsigned is
        type t_p is array (0 to 63) of integer;
        constant C_PH : t_p := (5, 1, 6, 3, 0, 7, 2, 4, 6, 2, 5, 0, 3, 7, 1, 4, 1, 6, 3, 5, 0, 2, 7, 4,
                                3, 0, 6, 1, 5, 2, 4, 7, 7, 3, 0, 5, 2, 6, 1, 4, 2, 5, 7, 1, 4, 0, 6, 3,
                                4, 7, 2, 6, 1, 3, 5, 0, 0, 4, 1, 7, 6, 3, 2, 5);
    begin
        return to_unsigned(C_PH(to_integer(i)), 3);
    end function;
    function f_sb(v : unsigned(3 downto 0)) return unsigned is
        type t_s is array (0 to 15) of integer;
        constant C_SB : t_s := (12, 5, 6, 11, 9, 0, 10, 13, 3, 14, 15, 8, 4, 7, 1, 2);
    begin
        return to_unsigned(C_SB(to_integer(v)), 4);
    end function;
    function f_spn(v : unsigned(15 downto 0); k : unsigned(15 downto 0)) return unsigned is
        variable s, p : unsigned(15 downto 0);
    begin
        s := v xor k;
        s := f_sb(s(15 downto 12)) & f_sb(s(11 downto 8)) & f_sb(s(7 downto 4)) & f_sb(s(3 downto 0));
        for b in 0 to 15 loop
            p((b * 4) mod 15 + (b / 15) * 15) := s(b);
        end loop;
        return p;
    end function;
    -- 12-bit hash (two S-box rounds) -> 8 bits: noise lattice, leucophore and reef cells
    function f_h12(v : unsigned(11 downto 0)) return unsigned is
        variable s, p : unsigned(11 downto 0);
    begin
        s := v xor x"5A3";
        s := f_sb(s(11 downto 8)) & f_sb(s(7 downto 4)) & f_sb(s(3 downto 0));
        p := s(4) & s(0) & s(9) & s(5) & s(1) & s(10) & s(6) & s(2) & s(11) & s(7) & s(3) & s(8);
        p := p xor x"C69";
        s := f_sb(p(11 downto 8)) & f_sb(p(7 downto 4)) & f_sb(p(3 downto 0));
        return s(11 downto 4) xor s(7 downto 0);
    end function;
    -- the cell hash, second stage: two S-box rounds of 12 bits, 8 bits out (the first stage is an add of
    -- the interleaved cell index and its rotation; checked in tools/hashcheck2.py: worst neighbour |r| 0.08)
    function f_hr(v : unsigned(11 downto 0)) return unsigned is
        variable s, p : unsigned(11 downto 0);
    begin
        s := f_sb(v(11 downto 8)) & f_sb(v(7 downto 4)) & f_sb(v(3 downto 0));
        p := s(4) & s(0) & s(9) & s(5) & s(1) & s(10) & s(6) & s(2) & s(11) & s(7) & s(3) & s(8);
        p := p xor x"3D5";
        return f_sb(p(11 downto 8)) & f_sb(p(7 downto 4));
    end function;
    -- ring distance, 10 bits: max(m, m - m/8 + n/2)
    function f_oct10(a, b : unsigned(9 downto 0)) return unsigned is
        variable m, n : unsigned(9 downto 0);
        variable r : unsigned(10 downto 0);
    begin
        if a > b then m := a; n := b; else m := b; n := a; end if;
        r := resize(m, 11) - resize(m(9 downto 3), 11) + resize(n(9 downto 1), 11);
        if r > resize(m, 11) then return r; else return resize(m, 11); end if;
    end function;
    -- radius index from the activation and the cell's sensitivity (x 0.875 / 1 / 1 / 1.125)
    function f_rs(a : unsigned(5 downto 0); s : unsigned(1 downto 0)) return unsigned is
        variable r : unsigned(6 downto 0);
    begin
        case s is
            when "00"   => r := resize(a, 7) - resize(a(5 downto 3), 7);
            when "11"   => r := resize(a, 7) + resize(a(5 downto 3), 7);
            when others => r := resize(a, 7);
        end case;
        if r > 63 then return to_unsigned(63, 6); else return r(5 downto 0); end if;
    end function;
    -- jitter code (3 hash bits -> 0..4) and its offset in px: (m - 2) c / 8 (brown), (m - 2) c / 16 (yellow, red)
    function f_jm(h : unsigned(2 downto 0)) return unsigned is
    begin
        return resize(shift_right(resize(h, 4) + 1, 1), 3);
    end function;
    function f_jp(m : unsigned(2 downto 0); c : unsigned(6 downto 0)) return signed is
    begin
        case to_integer(m) is
            when 0      => return -signed(resize(c(6 downto 2), 9));
            when 1      => return -signed(resize(c(6 downto 3), 9));
            when 3      => return signed(resize(c(6 downto 3), 9));
            when 4      => return signed(resize(c(6 downto 2), 9));
            when others => return to_signed(0, 9);
        end case;
    end function;
    -- the jitter, one's complement for the negative steps (-c/4 - 1, -c/8 - 1, 0, c/8, c/4): no negation chain
    function f_jq(m : unsigned(2 downto 0); c : unsigned(6 downto 0)) return signed is
    begin
        case to_integer(m) is
            when 0      => return not signed(resize(c(6 downto 2), 9));
            when 1      => return not signed(resize(c(6 downto 3), 9));
            when 3      => return signed(resize(c(6 downto 3), 9));
            when 4      => return signed(resize(c(6 downto 2), 9));
            when others => return to_signed(0, 9);
        end case;
    end function;
    function f_abs7(v : signed(8 downto 0)) return unsigned is
        variable a : signed(8 downto 0);
    begin
        if v < 0 then a := -v; else a := v; end if;
        if a > 127 then return to_unsigned(127, 7); else return unsigned(a(6 downto 0)); end if;
    end function;
    function f_bdx(s : unsigned(1 downto 0); a, b, n : signed(8 downto 0)) return signed is
    begin
        case s is
            when "01"   => return a;
            when "10"   => return b;
            when others => return n;
        end case;
    end function;
    -- all bits of d from bit lo up are zero
    function f_zhi(d : unsigned; lo : integer) return boolean is
    begin
        for i in d'range loop
            if i >= lo and d(i) = '1' then return false; end if;
        end loop;
        return true;
    end function;
    -- distance from |dx|, |dy|, 9 bits: max(m, m - m/8 + n/2) (within 3 %)
    function f_oct9(a, b : unsigned(8 downto 0)) return unsigned is
        variable m, n : unsigned(8 downto 0);
        variable r : unsigned(9 downto 0);
    begin
        if a > b then m := a; n := b; else m := b; n := a; end if;
        r := resize(m, 10) - resize(m(8 downto 3), 10) + resize(n(8 downto 1), 10);
        if r > resize(m, 10) then return r; else return resize(m, 10); end if;
    end function;
    -- distance from |dx|, |dy|: max(m, m - m/8 + n/2) (within 3 %)
    function f_oct(a, b : unsigned(11 downto 0)) return unsigned is
        variable m, n, r : unsigned(11 downto 0);
    begin
        if a > b then m := a; n := b; else m := b; n := a; end if;
        r := m - shift_right(m, 3) + shift_right(n, 1);
        if r > m then return r; else return m; end if;
    end function;

    -- virtual px per line, Q6 (= real px per line x xs / 2)
    function f_lpt(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(284, 9);
            when 4          => return to_unsigned(144, 9);
            when 8          => return to_unsigned(240, 9);
            when 12         => return to_unsigned(120, 9);
            when 1 | 2 | 10 => return to_unsigned(128, 9);
            when 5 | 6 | 14 => return to_unsigned(96, 9);
            when others     => return to_unsigned(64, 9);
        end case;
    end function;
    -- K5 bipolar speed magnitude x 256 (the centre still drifts at 0.1)
    function f_spd(g : unsigned(12 downto 0)) return unsigned is
        variable d : unsigned(12 downto 0);
    begin
        if g(12) = '1' then d := g - 4096; else d := 4096 - g; end if;
        if d(12 downto 3) < 26 then return to_unsigned(26, 10); else return d(12 downto 3); end if;
    end function;
    -- breathe level 0..255 (0.5 + 0.5 sin)
    function f_brl(z : unsigned(15 downto 0)) return unsigned is
    begin
        return to_unsigned(C_CU_SN(to_integer(z(15 downto 10))), 8);
    end function;
    -- flash gain (15 smoothstep(0.55, 1, P)) from P's top 6 bits
    function f_fgain(p : unsigned(5 downto 0)) return unsigned is
        type t_f is array (0 to 63) of integer;
        constant C_FG : t_f := (0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,1,1,2,2,3,4,4,5,6,7,7,8,9,10,10,11,12,12,13,14,14,14,15,15,15);
    begin
        return to_unsigned(C_FG(to_integer(p)), 4);
    end function;
    -- film drift: +-4 codes (40 nm) from a sine of the drift phase
    function f_sn3(z : unsigned(5 downto 0)) return signed is
        type t_f is array (0 to 63) of integer;
        constant C_S3 : t_f := (0,0,0,1,1,1,2,2,2,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,2,2,2,1,1,1,0,0,0,0,0,-1,-1,-1,-2,-2,-2,-3,-3,-3,-3,-3,-3,-3,-3,-3,-3,-3,-3,-3,-3,-3,-2,-2,-2,-1,-1,-1,0,0);
    begin
        return to_signed(C_S3(to_integer(z)), 7);
    end function;

    -- smoothstep weight, 0..15 (noise interpolation)
    function f_ss4(f : unsigned(5 downto 0)) return unsigned is
        type t_f is array (0 to 63) of integer;
        constant C_W : t_f := (0,0,0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,4,4,4,5,5,5,6,6,7,7,7,8,8,8,9,9,10,10,10,11,11,11,12,12,12,13,13,13,13,14,14,14,14,15,15,15,15,15,15,15,15,15,15);
    begin
        return to_unsigned(C_W(to_integer(f)), 4);
    end function;
    -- the film tilt: 5.5 sin, film codes
    function f_sin4(f : unsigned(5 downto 0)) return signed is
        type t_f is array (0 to 63) of integer;
        constant C_W : t_f := (0,1,1,2,2,3,3,4,4,4,5,5,5,5,5,5,5,5,5,5,5,5,4,4,4,3,3,2,2,1,1,0,0,-1,-1,-2,-2,-3,-3,-4,-4,-4,-5,-5,-5,-5,-5,-5,-5,-5,-5,-5,-5,-5,-4,-4,-4,-3,-3,-2,-2,-1,-1,0);
    begin
        return to_signed(C_W(to_integer(f)), 4);
    end function;

    type t_i64 is array (0 to 63) of integer;
    -- a^0.8 x 255
    constant C_G : t_i64 := (0, 9, 15, 21, 26, 31, 36, 41, 46, 50, 55, 59, 63, 67, 72, 76, 80, 83, 87, 91, 95, 99,
                             102, 106, 110, 113, 117, 120, 124, 127, 131, 134, 138, 141, 144, 148, 151, 154, 158,
                             161, 164, 168, 171, 174, 177, 180, 184, 187, 190, 193, 196, 199, 202, 206, 209, 212,
                             215, 218, 221, 224, 227, 230, 233, 255);
    -- K3 size, Q8: 2^(1.545 (i - 32) / 64) (0.59 .. 1.68, 1.0 at mid travel)
    constant C_SZ : t_i64 := (150,152,155,158,160,163,166,168,171,174,177,180,183,186,189,193,196,199,203,206,209,
                              213,217,220,224,228,232,235,239,243,248,252,256,260,265,269,274,278,283,288,293,298,
                              303,308,313,318,324,329,335,340,346,352,358,364,370,376,383,389,396,402,409,416,423,430);
    -- per-layer density K = 16 DEN thin(R) (DEN 0.75 / 0.66 / 0.85; thin = 0.5 + 0.5 sqrt(rmin / R))
    type t_k3 is array (0 to 2) of t_i64;
    constant C_KT : t_k3 := (
        (12,12,11,11,11,11,11,11,11,11,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,9,9,9,9,9,
         9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9),
        (11,10,10,10,10,9,9,9,9,9,9,9,9,9,9,9,9,9,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,
         8,8,8,8,8,8,8,8,8,8,8,8,8,8,7),
        (14,13,12,12,12,12,11,11,11,11,11,11,11,11,11,11,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,10,
         10,10,10,10,10,10,10,10,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9));
    type t_i3 is array (0 to 2) of integer;
    constant C_CELL : t_i3 := (1024, 1440, 2208);   -- pitch at size 1, virtual px Q6
    constant C_CPF  : t_i3 := (215, 215, 256);      -- column pitch / pitch, Q8
    constant C_RPF  : t_i3 := (346, 346, 256);      -- row pitch / pitch, Q8
    constant C_RMX  : t_i3 := (159, 169, 184);      -- rmax / pitch, Q8 (0.62 / 0.66 / 0.72)
    constant C_RMN  : t_i3 := (35, 42, 48);         -- rmin, virtual px Q4 (2.2 / 2.6 / 3.0)
    constant C_KF   : t_i3 := (14, 13, 16);         -- Keyed: flat disc density (1.2 DEN x 16)
    -- activation gains, Q8: base (0.12 + 0.88 P ...), cloud weight (0.15 / 0.45 / 0.95) x (0.25 + 0.95 P)
    constant C_B0 : t_i3 := (31, 26, 15);
    constant C_B1 : t_i3 := (225, 230, 241);
    constant C_W0 : t_i3 := (10, 29, 61);
    constant C_W1 : t_i3 := (36, 109, 231);
    type t_i12 is array (0 to 11) of integer;
    constant C_SG : t_i12 := (256, 256, 256, 179, 346, 205, 154, 256, 192, 320, 230, 256);   -- skin x layer gain
    type t_k16 is array (0 to 2) of unsigned(15 downto 0);
    type t_k12 is array (0 to 2) of unsigned(11 downto 0);
    constant C_HL  : t_k12 := (x"000", x"1E7", x"B92");

    attribute no_rw_check : boolean;
    type t_i4 is array (0 to 3) of integer;
    constant C_TN4 : t_i4 := (12, 1, 16, 12);       -- film thickness code at rest per skin (335 + toff nm)
    constant C_LS4 : t_i4 := (3, 2, 1, 0);          -- leucophore strength per skin (white, 3/4, 1/2, none)

    ---------------------------------------------------------------------------
    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xsf  : unsigned(11 downto 0) := to_unsigned(2048, 12);   -- 2 / xs, Q11 (px per virtual px)
    signal s_xs2  : unsigned(12 downto 0) := to_unsigned(2048, 13);   -- xs / 2, Q11 (virtual px per px)
    signal s_fyp  : unsigned(8 downto 0) := to_unsigned(64, 9);
    signal s_lpx  : unsigned(8 downto 0) := to_unsigned(64, 9);
    signal s_rt   : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(6 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- [A] generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);   -- microcode output
    signal g_start : std_logic := '0';

    -- sync delays: a 64-entry ring in block RAM (read C_SYL - 2 behind the write, then one fabric register)
    type t_syr is array (0 to 63) of std_logic_vector(3 downto 0);
    signal syr : t_syr := (others => "1111");
    attribute no_rw_check of syr : signal is true;
    signal sy_wp : unsigned(5 downto 0) := to_unsigned(C_SYL - 2, 6);
    signal sy_rp : unsigned(5 downto 0) := (others => '0');
    signal sy_q, sy_f : std_logic_vector(3 downto 0) := "1111";
    signal av : std_logic_vector(0 to C_AVO) := (others => '0');

    -- [B] switches (field latched)
    signal s_s7, s_s8, s_s9, s_s10, s_src : std_logic := '0';
    signal c_skin : unsigned(1 downto 0) := "00";
    signal s_k4 : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [C] the per-field microcode engine (cuttle.py: program(), Ucpu)
    signal s_pcnt : unsigned(12 downto 0) := (others => '0');   -- camera presence: pixels above ~6 %
    signal s_pres : std_logic := '0';
    signal u_run  : std_logic := '0';
    signal u_ph   : unsigned(1 downto 0) := "01";
    signal u_pc   : unsigned(8 downto 0) := (others => '0');
    signal mc_q, u_ir : std_logic_vector(23 downto 0) := (others => '0');
    signal u_op   : unsigned(4 downto 0);
    signal u_src  : unsigned(3 downto 0);
    signal u_am   : unsigned(2 downto 0);
    signal u_imm  : unsigned(11 downto 0);
    signal u_ka   : unsigned(7 downto 0) := (others => '0');
    signal u_acc  : unsigned(16 downto 0) := (others => '0');
    signal u_opd  : unsigned(15 downto 0) := (others => '0');
    signal u_kn   : unsigned(9 downto 0) := (others => '0');
    signal u_ix   : unsigned(6 downto 0) := (others => '0');
    signal u_l    : unsigned(1 downto 0) := "00";
    signal u_flag, u_prs, u_x : std_logic := '0';
    -- pre-decoded at F (X follows F at once): adder controls, the acc result, OUT groups; u_x is the X clock
    signal d_inv, d_ci, d_ld, d_s, d_ns, d_mm, d_mmp, u_mmld, u_mact : std_logic := '0';
    signal d_og : std_logic_vector(0 to 4) := (others => '0');
    signal u_mb   : unsigned(10 downto 0) := (others => '0');
    signal u_mn   : unsigned(3 downto 0) := (others => '0');
    signal u_sn   : unsigned(4 downto 0) := (others => '0');
    signal u_sk   : unsigned(1 downto 0) := "00";
    signal u_ws   : std_logic_vector(0 to 7) := (others => '0');   -- strobes: W_BB W_FB W_UY N_OXL N_OXH N_RYL N_RYH -
    signal u_wd   : unsigned(15 downto 0) := (others => '0');
    signal k_q, pr_q : std_logic_vector(15 downto 0) := (others => '0');
    -- the register file (block RAM; written at X, read at R)
    type t_rf is array (0 to 255) of std_logic_vector(15 downto 0);
    function f_rfinit return t_rf is
        variable r : t_rf;
    begin
        for i in 0 to 255 loop r(i) := C_CU_RFI(i); end loop;
        return r;
    end function;
    signal rf : t_rf := f_rfinit;
    attribute no_rw_check of rf : signal is true;
    signal rf_we : std_logic;
    signal rf_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal tw_we : std_logic;
    signal tw_wa : unsigned(7 downto 0);
    signal tw_wd : std_logic_vector(15 downto 0);

    type t_u7  is array (0 to 2) of unsigned(6 downto 0);
    type t_u8  is array (0 to 2) of unsigned(7 downto 0);
    signal e_c   : t_u7 := (to_unsigned(13, 7), to_unsigned(19, 7), to_unsigned(35, 7));  -- column pitch, px
    signal e_r   : t_u7 := (to_unsigned(22, 7), to_unsigned(30, 7), to_unsigned(35, 7));  -- row pitch, px
    signal e_qs  : t_u7 := (others => (others => '0'));
    signal e_ks  : t_u8 := (others => (others => '0'));                  -- first column index
    -- activation tables (index = layer (2) | code (5)): base mottle, cloud, camera
    type t_at is array (0 to 127) of std_logic_vector(7 downto 0);
    signal atb, atc, atm : t_at := (others => (others => '0'));
    attribute no_rw_check of atb : signal is true;
    attribute no_rw_check of atc : signal is true;
    attribute no_rw_check of atm : signal is true;
    signal at_we : std_logic_vector(0 to 2);
    signal at_wa : unsigned(6 downto 0);
    signal at_wd : std_logic_vector(7 downto 0);
    signal atb_ra, atc_ra, atm_ra : unsigned(6 downto 0) := (others => '0');
    signal atb_q, atc_q, atm_q : std_logic_vector(7 downto 0) := (others => '0');
    -- per-field skin constants (microcode outputs)
    signal e_ax, e_bx : unsigned(15 downto 0) := (others => '0');         -- cloud VCO: per px, per line
    signal e_af, e_bf : unsigned(15 downto 0) := (others => '0');         -- flash VCO: per px, per line
    signal e_ry  : unsigned(15 downto 0) := (others => '0');              -- rings: y per line (Q12)
    signal e_tio : unsigned(7 downto 0) := (others => '0');               -- tilt offset (ti - 4 tf), Q8
    signal e_tc  : unsigned(7 downto 0) := (others => '0');               -- cloud phase (rings), Q8
    signal e_fg  : unsigned(3 downto 0) := (others => '0');               -- flash gain
    signal e_kf  : unsigned(5 downto 0) := (others => '0');               -- flash closes the sacs
    signal e_gi  : unsigned(7 downto 0) := (others => '0');               -- iridophore weight gain
    signal e_kq  : unsigned(1 downto 0) := (others => '0');               -- camera thickens the film
    signal e_tn  : signed(6 downto 0) := (others => '0');                 -- film code at rest + drift
    signal e_nxa : unsigned(5 downto 0) := to_unsigned(21, 6);            -- noise: lattice Q12 per px
    signal e_nya : unsigned(8 downto 0) := to_unsigned(21, 9);            -- noise: lattice Q12 per line
    ---------------------------------------------------------------------------
    -- [S] source: camera luma, or Osc (the flash VCO's bands); two horizontal one-poles (light ~3 px, wide ~32 px)
    signal s_lin : unsigned(7 downto 0) := (others => '0');
    signal s_l18 : unsigned(11 downto 0) := (others => '0');        -- lin x 17
    signal s_lav, s_lav2, s_lav3 : std_logic := '0';
    signal s_h1  : unsigned(11 downto 0) := (others => '0');        -- light pole (1/4)
    signal s_w1  : unsigned(12 downto 0) := (others => '0');        -- wide pole (1/32), x 2
    signal s_al  : signed(9 downto 0) := (others => '0');            -- 2 h - w / 2, units of 16
    signal s_alc : unsigned(7 downto 0) := (others => '0');
    signal s_cam, s_camd : unsigned(4 downto 0) := (others => '0');   -- aperture-corrected code, light blur code
    ---------------------------------------------------------------------------
    -- [L] line state shared by the layers (the stage-T pixel)
    signal l_x    : signed(12 downto 0) := (others => '0');
    signal l_run, l_first, l_line0, l_act : std_logic := '0';
    signal l_ev, l_end : std_logic := '0';                     -- line event (l_x = -20), end of the run
    signal l_yf   : unsigned(5 downto 0) := (others => '0');   -- the line's y fraction (Q6)
    signal l_dn   : unsigned(2 downto 0) := (others => '0');   -- px from this line to the next
    signal l_yq   : t_u7 := (others => (others => '0'));       -- per layer: y = yj e_r + yq
    signal l_yj   : t_u8 := (others => (others => '0'));
    -- the next line's row step, worked out ahead from the held state (settles 3 clocks after any change;
    -- line events are a line apart): y fraction + step, each layer's row phase + the rows, minus its pitch
    signal r_vs   : unsigned(9 downto 0) := (others => '0');
    signal r_vs2  : unsigned(2 downto 0) := (others => '0');
    signal r_vq   : t_u8 := (others => (others => '0'));
    type t_u9l is array (0 to 2) of unsigned(8 downto 0);
    signal r_vr   : t_u9l := (others => (others => '0'));

    -- [N] value noise NA (192 virtual px lattice): per pixel a horizontal smoothstep between two lattice columns,
    -- each the vertical smoothstep of two hashed rows; a short job works out a line's first three columns in the
    -- blanking before it, and the next column at each crossing
    signal n_ox  : unsigned(21 downto 0) := (others => '0');
    signal n_ry  : unsigned(17 downto 0) := (others => '0');   -- row (17:12), fraction Q12
    signal n_go  : std_logic := '0';
    signal n_iq  : unsigned(2 downto 0) := (others => '0');      -- column rows still to issue
    signal n_ic, n_col : unsigned(5 downto 0) := (others => '0');
    signal n_ir  : std_logic := '0';
    signal n_it  : unsigned(1 downto 0) := "00";
    signal n_w4  : unsigned(3 downto 0) := (others => '0');
    signal n_hin : unsigned(11 downto 0) := (others => '0');
    signal n_t0, n_t1, n_t2, n_t3, n_t4 : unsigned(3 downto 0) := (others => '0');   -- valid, row, tag
    signal n_h, n_hlo, n_hl3, n_hl4, n_hl5 : unsigned(7 downto 0) := (others => '0');
    signal n_dq  : signed(5 downto 0) := (others => '0');
    signal n_w2  : unsigned(3 downto 0) := (others => '0');
    signal n_p01, n_p23 : signed(9 downto 0) := (others => '0');
    signal n_p   : signed(9 downto 0) := (others => '0');
    -- pixel side
    signal p_fx  : unsigned(11 downto 0) := (others => '0');
    signal p_v0, p_v1, p_vn, p_v0d, p_v0e : unsigned(7 downto 0) := x"80";
    signal p_w   : unsigned(3 downto 0) := (others => '0');
    signal p_dq  : signed(5 downto 0) := (others => '0');
    signal p_s01, p_s23 : signed(9 downto 0) := (others => '0');
    signal na    : unsigned(7 downto 0) := x"80";                 -- the noise (stage ~T)

    -- [W] wave VCOs: the passing clouds (bands, or rings: the same accumulator then holds x), the flash wave
    -- (its accumulator also carries the iridophore tilt, at four times its frequency)
    signal w_ba, w_bb, w_fa, w_fb, w_uy : unsigned(15 downto 0) := (others => '0');
    signal w_ax, w_ay : unsigned(9 downto 0) := (others => '0');
    signal w_sx, w_sy, w_sx2, w_sy2, w_sx3, w_sy3 : std_logic := '0';
    signal w_r, w_r2 : unsigned(10 downto 0) := (others => '0');
    signal w_n5x, w_n5y : unsigned(4 downto 0) := (others => '0');
    signal th_q  : std_logic_vector(3 downto 0) := (others => '0');
    signal th_ra : unsigned(9 downto 0) := (others => '0');
    signal w_wp  : unsigned(7 downto 0) := (others => '0');       -- warp, turns Q8
    signal w_pb, w_pr, w_pf, w_pt : unsigned(7 downto 0) := (others => '0');   -- phases, turns Q8
    signal w_cl6 : unsigned(5 downto 0) := (others => '0');
    signal w_fl4, w_flr : unsigned(3 downto 0) := (others => '0');
    signal w_f01, w_f23 : unsigned(7 downto 0) := (others => '0');
    signal w_sn  : signed(3 downto 0) := (others => '0');
    signal cl5 : unsigned(4 downto 0) := (others => '0');
    signal fl4 : unsigned(3 downto 0) := (others => '0');
    ---------------------------------------------------------------------------
    -- [E] the three dot generators: one shared load pipeline (4-phase round robin: brown, yellow, brown, red)
    signal g_go : std_logic_vector(0 to 2) := (others => '0');
    -- pending requests (0 yellow, 1 red, 2 brown cell a; brown cell b), their column, kind and wait
    signal pq_a : std_logic_vector(0 to 2) := (others => '0');
    signal pq_b : std_logic := '0';
    signal pq_k : t_u8 := (others => (others => '0'));
    type t_u2 is array (0 to 2) of unsigned(1 downto 0);
    signal pq_sel, pq_w : t_u2 := (others => "00");
    signal pq_wb : unsigned(1 downto 0) := "00";
    type t_tg is array (0 to 8) of unsigned(1 downto 0);
    signal q_t, q_w : t_tg := (others => "00");
    signal q_v, q_b, pl0 : std_logic_vector(0 to 8) := (others => '0');
    type t_pk is array (0 to 8) of unsigned(7 downto 0);
    signal pk : t_pk := (others => (others => '0'));
    type t_ps is array (0 to 5) of unsigned(1 downto 0);
    signal psel : t_ps := (others => "00");
    signal r_n, r_cl, r_cam : unsigned(4 downto 0) := (others => '0');
    signal r_fl : unsigned(3 downto 0) := (others => '0');
    -- the activation
    signal a_b1, a_c1, a_m1 : unsigned(5 downto 0) := (others => '0');
    signal a_f01, a_f23, a_fk : unsigned(9 downto 0) := (others => '0');
    signal a_s2 : unsigned(6 downto 0) := (others => '0');
    signal a_m2 : signed(8 downto 0) := (others => '0');
    signal a_s3 : signed(9 downto 0) := (others => '0');
    signal a_act : unsigned(5 downto 0) := (others => '0');
    -- the geometry
    signal p_ph : unsigned(2 downto 0) := (others => '0');
    signal p_jb : unsigned(7 downto 0);
    signal p_P, p_tp, p_ja, p_ja_c : unsigned(7 downto 0) := (others => '0');
    signal p_t : signed(8 downto 0) := (others => '0');
    signal p_rp4 : std_logic := '0';
    signal p_rp : std_logic_vector(5 to 7) := (others => '0');
    signal p_dy, p_bx, p_dx, p_dx7, p_dx8 : signed(8 downto 0) := (others => '0');
    signal p_qa : signed(8 downto 0) := (others => '0');
    signal p_qc : unsigned(6 downto 0) := (others => '0');
    signal p_R, p_R0, p_R07, p_Rc : unsigned(5 downto 0) := (others => '0');
    signal p_kv, p_kv7, p_kv8 : unsigned(1 downto 0) := "00";
    signal p_cap : std_logic_vector(3 to 6) := (others => '0');
    type t_pc is array (3 to 6) of unsigned(7 downto 0);
    signal p_ck, p_cj : t_pc := (others => (others => '0'));
    signal nx_cap : std_logic_vector(0 to 2) := (others => '0');
    signal nx_ck, nx_cj : t_u8 := (others => (others => '0'));
    signal ha_in, ha_1 : unsigned(11 downto 0) := (others => '0');
    signal ha_2 : unsigned(7 downto 0) := (others => '0');
    type t_v8 is array (0 to 2) of std_logic_vector(7 downto 0);
    signal cs_q : t_v8 := (others => (others => '0'));
    -- the tables: sac thresholds and densities (layer & radius index), squares
    type t_tk is array (0 to 255) of std_logic_vector(15 downto 0);
    signal tk : t_tk := (others => (others => '0'));
    attribute no_rw_check of tk : signal is true;
    signal tk_q, tk_f : std_logic_vector(15 downto 0) := (others => '0');
    signal tk_ra : unsigned(7 downto 0) := (others => '0');
    -- squares by the signed offset's low byte (|dx|, |dy| < 128 by construction); -128 reads 127^2
    type t_sq is array (0 to 255) of std_logic_vector(13 downto 0);
    function f_sqinit return t_sq is
        variable r : t_sq;
    begin
        for i in 0 to 127 loop r(i) := std_logic_vector(to_unsigned(i * i, 14)); end loop;
        for i in 128 to 255 loop
            if i = 128 then r(i) := std_logic_vector(to_unsigned(127 * 127, 14));
            else r(i) := std_logic_vector(to_unsigned((256 - i) * (256 - i), 14)); end if;
        end loop;
        return r;
    end function;
    constant C_SQ : t_sq := f_sqinit;
    signal sqx_q, sqy_q : std_logic_vector(13 downto 0) := (others => '0');
    signal sqx_f, sqy_f, sqy_f2 : unsigned(13 downto 0) := (others => '0');
    signal sqx_ra, sqy_ra : unsigned(7 downto 0) := (others => '0');
    signal p_d8 : unsigned(14 downto 0) := (others => '0');
    type t_d7 is array (0 to 2) of unsigned(6 downto 0);
    signal ly_d : t_d7 := (others => (others => '0'));   -- layer densities, stage C_D
    type t_cs is array (0 to 511) of std_logic_vector(7 downto 0);
    ---------------------------------------------------------------------------
    -- [K] the skin under the pigment: iridophore film and patches; the spot grid (leucophores, or Reef rings)
    signal e_gc  : unsigned(7 downto 0) := to_unsigned(17, 8);    -- grid pitch, px
    signal e_gjc : unsigned(6 downto 0) := to_unsigned(17, 7);    -- jitter base (c / 4, c / 8 steps)
    signal e_gr0 : unsigned(7 downto 0) := to_unsigned(4, 8);     -- radius, px Q1
    signal e_grs : unsigned(2 downto 0) := to_unsigned(2, 3);     -- radius step per hash level, px Q1
    signal e_gw  : unsigned(6 downto 0) := to_unsigned(16, 7);    -- reef ring half width, px Q1
    signal e_gwd : unsigned(7 downto 0) := to_unsigned(24, 8);    -- reef dark rim / leucophore halo, px Q1
    signal e_grf, e_gon : std_logic := '0';                       -- reef mode; the grid shows (microcode)
    signal g_y   : unsigned(13 downto 0) := (others => '0');      -- row phase, px Q6
    signal g_ny  : unsigned(14 downto 0) := (others => '0');      -- row phase + step (ahead)
    signal g_nw  : unsigned(15 downto 0) := (others => '0');      -- ... minus the pitch
    signal g_j, g_k : unsigned(5 downto 0) := (others => '0');
    signal g_x   : unsigned(7 downto 0) := (others => '0');
    signal g_hin : unsigned(11 downto 0) := (others => '0');
    signal g_hn  : unsigned(7 downto 0) := (others => '0');
    signal g_cxn, g_cyn, g_cx, g_cy : signed(8 downto 0) := (others => '0');
    signal g_rn, g_r : unsigned(7 downto 0) := (others => '0');
    signal g_dx, g_dy : signed(8 downto 0) := (others => '0');
    signal g_ax, g_ay : unsigned(8 downto 0) := (others => '0');
    signal g_r1, g_r2, g_r3 : unsigned(7 downto 0) := (others => '0');
    signal g_d   : unsigned(9 downto 0) := (others => '0');
    signal g_e   : signed(10 downto 0) := (others => '0');
    signal g_in, g_out : std_logic := '0';
    signal k_lm  : std_logic := '0';                              -- leucophore mask (NA low)
    signal k_tn1 : signed(7 downto 0) := (others => '0');
    signal k_nt, k_ct : unsigned(3 downto 0) := (others => '0');
    signal k_tn  : unsigned(4 downto 0) := (others => '0');
    signal k_r4  : unsigned(3 downto 0) := (others => '0');
    signal k_i01, k_i23 : unsigned(7 downto 0) := (others => '0');
    signal k_iw  : unsigned(1 downto 0) := "00";
    signal k_fl2 : unsigned(1 downto 0) := "00";

    ---------------------------------------------------------------------------
    -- [P] colour: pigment and base densities (log domain), one exp table per channel, RGB -> YUV
    signal pa0_q, pa1_q, pa2_q, tf_q : std_logic_vector(14 downto 0) := (others => '0');
    signal pa0_ra, pa1_ra, pa2_ra : unsigned(7 downto 0) := (others => '0');
    signal tf_ra : unsigned(8 downto 0) := (others => '0');
    signal c_pa0, c_pa1, c_pa2, c_tf : std_logic_vector(14 downto 0) := (others => '0');
    type t_c7 is array (0 to 2) of unsigned(6 downto 0);
    type t_c5 is array (0 to 2) of unsigned(4 downto 0);
    type t_c8 is array (0 to 2) of unsigned(7 downto 0);
    signal c_pig : t_c7 := (others => (others => '0'));
    signal c_bas : t_c5 := (others => (others => '0'));
    signal c_tot : t_c8 := (others => (others => '0'));
    signal ex0_q, ex1_q, ex2_q : std_logic_vector(7 downto 0) := (others => '0');
    signal c_xr, c_xg, c_xb : unsigned(7 downto 0) := (others => '0');
    signal c_a1, c_a2 : unsigned(11 downto 0) := (others => '0');
    signal c_ys : unsigned(11 downto 0) := (others => '0');
    signal c_r16, c_b16, c_r16b, c_b16b : unsigned(11 downto 0) := (others => '0');
    signal c_y10 : unsigned(10 downto 0) := (others => '0');
    signal c_db, c_dr : signed(12 downto 0) := (others => '0');
    signal c_cb, c_cr : signed(11 downto 0) := (others => '0');
    signal c_yc : unsigned(9 downto 0) := (others => '0');
    -- flags carried down the colour path (index = stage)
    signal f_in, f_out : std_logic_vector(41 to 51) := (others => '0');
    constant C_BLY : integer := C_CU_BLUE_Y;
    constant C_TINT_R : integer := 5;
    constant C_TINT_G : integer := 4;
    constant C_TINT_B : integer := 1;

    ---------------------------------------------------------------------------
    -- [F] output conditioning
    signal s_yF, s_uF, s_vF : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal yd : t_u10(1 to 5) := (others => to_unsigned(64, 10));
    type t_cr is array (0 to 15) of std_logic_vector(15 downto 0);
    signal cring : t_cr := (others => x"8080");
    attribute no_rw_check of cring : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_fa : std_logic_vector(15 downto 0) := x"8080";
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal s_y1, s_y2, s_u2, s_v2, s_y3, s_u3, s_v3 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y4 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u4, s_v4 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal c_y51, c_u51, c_v51 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal e_gls : unsigned(1 downto 0) := "11";                  -- leucophore strength (skin)
    signal g_msk : std_logic := '0';

begin
    ---------------------------------------------------------------------------
    -- the sync delay ring (block RAM)
    ---------------------------------------------------------------------------
    p_syr : process(clk)
    begin
        if rising_edge(clk) then
            syr(to_integer(sy_wp)) <= '1' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            sy_q <= syr(to_integer(sy_rp));
            sy_f <= sy_q;
            sy_wp <= sy_wp + 1; sy_rp <= sy_rp + 1;
        end if;
    end process p_syr;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] SWITCHES
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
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
            elsif s_zc /= 127 then
                s_zc <= s_zc + 1;
            end if;

            -- width (max avid run) of the field; camera presence (pixels above ~7 %)
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
                if data_in.y(9 downto 7) /= "000" and s_pcnt(12) = '0' then s_pcnt <= s_pcnt + 1; end if;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_pres <= s_pcnt(12) or s_src;
                s_pcnt <= (others => '0');
                s_s7  <= registers_in(6)(0);
                s_s8  <= registers_in(6)(1);
                s_s9  <= registers_in(6)(2);
                s_s10 <= registers_in(6)(3);
                s_src <= registers_in(6)(4);
                s_xs  <= s_xsr;
                s_fyp <= f_ypt(s_tid);
                s_lpx <= f_lpt(s_tid);
                s_rt  <= f_rate(s_tid);
                case to_integer(s_xsr) is
                    when 4      => s_xsf <= to_unsigned(1024, 12); s_xs2 <= to_unsigned(4096, 13);
                    when 3      => s_xsf <= to_unsigned(1365, 12); s_xs2 <= to_unsigned(3072, 13);
                    when others => s_xsf <= to_unsigned(2048, 12); s_xs2 <= to_unsigned(2048, 13);
                end case;
            end if;

            -- K4 Skin: a register under 4 is the label index (program load); else 4 zones of 256 with
            -- hysteresis (a new zone latches 16 counts inside it), the two ends exempt
            s_k4 <= unsigned(registers_in(3));
            if s_k4 < 4 then
                c_skin <= s_k4(1 downto 0);
            elsif s_k4(9 downto 8) /= c_skin then
                if (s_k4(7 downto 4) /= "0000" and s_k4(7 downto 4) /= "1111")
                   or s_k4(9 downto 8) = "00" or s_k4(9 downto 8) = "11" then
                    c_skin <= s_k4(9 downto 8);
                end if;
            end if;

            av(1 to C_AVO) <= av(0 to C_AVO - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    ---------------------------------------------------------------------------
    -- [C] THE PER-FIELD MICROCODE ENGINE (cuttle.py: program() is the code, Ucpu its bit-exact model).  Four
    -- clocks an instruction: D decodes (operand address = imm + mode offset; the next pc, which the microcode
    -- ROM reads at once), R reads the block RAMs (constants, parameters, register file), F muxes the operand into
    -- fabric, X executes.  MUL / MSQ (eleven clocks) and shifts (one clock a bit) run on a serial unit that the
    -- next X waits for.  It restarts from pc 0 in every field's vblank zone and halts at the end of the program.
    ---------------------------------------------------------------------------
    u_op  <= unsigned(u_ir(23 downto 19));
    u_src <= unsigned(u_ir(18 downto 15));
    u_am  <= unsigned(u_ir(14 downto 12));
    u_imm <= unsigned(u_ir(11 downto 0));
    -- X: the cycle that executes is flagged by F (u_x, a register): F waits for the serial unit, X follows at once
    -- block-RAM writes straight from X: ST (register file), TKW (thresholds), ATW (activation tables)
    rf_we <= '1' when u_x = '1' and u_op = 12 else '0';
    tw_we <= '1' when u_x = '1' and u_op = 25 else '0';
    tw_wa <= u_l & u_ix(5 downto 0);
    tw_wd <= std_logic_vector(u_acc(11 downto 0)) & std_logic_vector(u_opd(3 downto 0));   -- T <= 4088
    at_we(0) <= '1' when u_x = '1' and u_op = 26 and u_imm(1 downto 0) = "00" else '0';
    at_we(1) <= '1' when u_x = '1' and u_op = 26 and u_imm(1 downto 0) = "01" else '0';
    at_we(2) <= '1' when u_x = '1' and u_op = 26 and u_imm(1 downto 0) = "10" else '0';
    at_wa <= u_l & u_ix(4 downto 0);
    at_wd <= "00" & std_logic_vector(u_acc(5 downto 0)) when u_acc(16 downto 6) = 0 else x"3F";

    p_cpu : process(clk)
        variable v_off : unsigned(7 downto 0);
        variable v_npc : unsigned(8 downto 0);
        variable v_ix1 : unsigned(6 downto 0);
        variable v_cnt : unsigned(6 downto 0);
        variable v_o   : unsigned(15 downto 0);
        variable v_y, v_s : unsigned(16 downto 0);
        variable v_ci  : unsigned(0 downto 0);
        variable v_d   : integer range 0 to 127;
    begin
        if rising_edge(clk) then
            u_ws <= (others => '0');
            -- the one adder: a multiply step (ACC + A when B's low bit is set; A waits in opd), or the X
            -- stage's op: ACC + opd; ACC + ~opd + 1 (SUB MAX MIN); ACC + ~opd, inverted (RSB NEGF; TST's sign)
            if u_mact = '1' then
                if u_mb(0) = '1' then v_y := '0' & u_opd; else v_y := (others => '0'); end if;
                v_ci := "0";
            else
                if d_inv = '1' then v_y := not ('0' & u_opd); else v_y := '0' & u_opd; end if;
                v_ci(0) := d_ci;
            end if;
            v_s := u_acc + v_y + v_ci;
            -- the serial unit: P = A x B / 2048 accumulated in ACC (from B's low bit); or a one-bit shift
            u_x <= '0'; d_og <= (others => '0'); u_mmld <= '0';
            if u_mact = '1' then
                u_acc <= '0' & v_s(16 downto 1);
                u_mb <= shift_right(u_mb, 1);
                u_mn <= u_mn - 1;
                if u_mn = 1 then u_mact <= '0'; end if;
            elsif u_sn /= 0 then
                case u_sk is
                    when "00"   => u_acc <= '0' & u_acc(16 downto 1);           -- SHR
                    when "01"   => u_acc <= u_acc(15 downto 0) & '0';           -- SHL
                    when others => u_acc <= u_acc(16) & u_acc(16 downto 1);     -- ASR
                end case;
                u_sn <= u_sn - 1;
            end if;

            if u_mmld = '1' then u_acc <= '0' & u_opd; end if;   -- MAX / MIN, decided at X
            if u_run = '1' then
                case u_ph is
                    when "00" =>    -- D
                        v_off := (others => '0');
                        case to_integer(u_am) is
                            when 1      => v_off := '0' & u_ix;
                            when 2      => v_off := "000000" & u_l;
                            when 3      => v_off := '0' & u_l & u_ix(4 downto 0);
                            when 4      => v_off := "000000" & c_skin;
                            when 5      => v_off := "0000" & c_skin & u_l;
                            when others => null;
                        end case;
                        u_ka <= u_imm(7 downto 0) + v_off;
                        v_ix1 := u_ix + 1;
                        case to_integer(u_imm(11 downto 9)) is
                            when 0      => v_cnt := to_unsigned(2, 7);
                            when 1      => v_cnt := to_unsigned(3, 7);
                            when 2      => v_cnt := to_unsigned(8, 7);
                            when 3      => v_cnt := to_unsigned(32, 7);
                            when others => v_cnt := to_unsigned(64, 7);
                        end case;
                        v_npc := u_pc + 1;
                        if (u_op = 21 and v_ix1 /= v_cnt) or u_op = 22 or (u_op = 23 and u_flag = '1')
                           or (u_op = 24 and u_flag = '0') then
                            v_npc := u_imm(8 downto 0);
                        end if;
                        u_pc <= v_npc;
                        u_ph <= "01";
                    when "01" =>    -- R (the block RAMs read u_ka; the knobs too)
                        u_kn <= unsigned(registers_in(to_integer(u_ka(2 downto 0))));
                        u_ph <= "10";
                    when "10" =>    -- F (waits for the serial unit: a multiply keeps A in opd)
                      if u_mn = 0 and u_sn = 0 then
                        case to_integer(u_src) is
                            when 0      => v_o := resize(u_imm, 16);
                            when 1      => v_o := unsigned(k_q);
                            when 2      => v_o := resize(unsigned(k_q(9 downto 0)), 16);
                            when 3      => v_o := resize(unsigned(k_q(15 downto 10)), 16);
                            when 4      =>
                                case u_l is
                                    when "00"   => v_o := resize(unsigned(k_q(11 downto 10)), 16) + 9;
                                    when "01"   => v_o := resize(unsigned(k_q(13 downto 12)), 16) + 8;
                                    when others => v_o := resize(unsigned(k_q(15 downto 14)), 16) + 9;
                                end case;
                            when 5      => v_o := unsigned(rf_q);
                            when 6      => v_o := resize(u_kn, 16);
                            when 7      => v_o := resize(s_xsf, 16);
                            when 8      => v_o := resize(s_xs2, 16);
                            when 9      => v_o := resize(s_lpx, 16);
                            when 10     => v_o := resize(s_rt, 16);
                            when 11     => v_o := resize(s_w, 16);
                            when 12     => v_o := unsigned(pr_q);
                            when 13     =>
                                if pr_q(15) = '1' then v_o := resize(unsigned(not pr_q(7 downto 0)), 16);
                                else v_o := resize(unsigned(pr_q(7 downto 0)), 16); end if;
                            when 14     => v_o := resize(u_ix(5 downto 0) & '1', 16);
                            when others => v_o := (others => '0');
                        end case;
                        u_opd <= v_o;
                        u_prs <= pr_q(15);
                        -- pre-decode for X (the flag cannot change before X)
                        if u_op = 3 or u_op = 4 or u_op = 5 or u_op = 6 or u_op = 14 or u_op = 18 then d_inv <= '1'; else d_inv <= '0'; end if;
                        if u_op = 3 or u_op = 5 or u_op = 6 then d_ci <= '1'; else d_ci <= '0'; end if;
                        if u_op = 1 or (u_op = 17 and u_flag = '1') then d_ld <= '1'; else d_ld <= '0'; end if;
                        if u_op = 2 or u_op = 3 then d_s <= '1'; else d_s <= '0'; end if;
                        if u_op = 4 or (u_op = 18 and u_flag = '1') then d_ns <= '1'; else d_ns <= '0'; end if;
                        if u_op = 5 or u_op = 6 then d_mm <= '1'; else d_mm <= '0'; end if;
                        if u_op = 5 then d_mmp <= '1'; else d_mmp <= '0'; end if;
                        if u_op = 13 then
                            for g in 0 to 4 loop
                                if u_ir(18 downto 15) = std_logic_vector(to_unsigned(g, 4)) then d_og(g) <= '1'; end if;
                            end loop;
                        end if;
                        u_x <= '1';
                        u_ph <= "11";
                      end if;
                    when others => null;   -- X: below, on u_x
                end case;
            end if;
            if u_x = '1' then
                if d_ld = '1' then u_acc <= '0' & u_opd;
                elsif d_s = '1' then u_acc <= v_s;
                elsif d_ns = '1' then u_acc <= not v_s;
                end if;
                case to_integer(u_op) is
                    when 5 | 6  => if v_s(16) = d_mmp then u_mmld <= '1'; end if;     -- MAX MIN (the load: next clock)
                    when 7      =>                                                     -- MUL
                        u_opd <= u_acc(15 downto 0); u_mb <= u_opd(10 downto 0);
                        u_acc <= (others => '0'); u_mn <= to_unsigned(11, 4); u_mact <= '1';
                    when 9 | 10 | 11 =>                                                -- SHR SHL ASR
                        u_sn <= u_imm(4 downto 0);
                        u_sk <= resize(u_op - 9, 2);
                    when 14     => u_flag <= not v_s(16);                              -- TST
                    when 15     =>                                                     -- TSTF
                        case to_integer(u_src) is
                            when 0      => u_flag <= s_pres;
                            when 1      => u_flag <= not s_pres;
                            when 2      => u_flag <= s_s7;
                            when 3      => if s_xs = 4 then u_flag <= '1'; else u_flag <= '0'; end if;
                            when 4      => if s_xs /= 4 then u_flag <= '1'; else u_flag <= '0'; end if;
                            when 5      => if s_xs = 3 then u_flag <= '1'; else u_flag <= '0'; end if;
                            when 6      => if u_l = 0 then u_flag <= '1'; else u_flag <= '0'; end if;
                            when 7      => if u_l /= 0 then u_flag <= '1'; else u_flag <= '0'; end if;
                            when 8      => if u_l = 1 then u_flag <= '1'; else u_flag <= '0'; end if;
                            when 9      => if u_l = 2 then u_flag <= '1'; else u_flag <= '0'; end if;
                            when 10     => if u_l /= 2 then u_flag <= '1'; else u_flag <= '0'; end if;
                            when 11     => u_flag <= u_prs;
                            when 12     => if c_skin = 3 then u_flag <= '1'; else u_flag <= '0'; end if;
                            when others => u_flag <= s_s8;
                        end case;
                    when 16     => u_flag <= u_acc(16) xor u_imm(0);                   -- TSTN
                    when 19     =>                                                     -- SETIX
                        if u_src = 15 then u_ix <= u_acc(6 downto 0); else u_ix <= u_opd(6 downto 0); end if;
                    when 20     => u_l <= u_acc(1 downto 0);                           -- SETL
                    when 21     => u_ix <= u_ix + 1;                                   -- LOOP
                    when 27     => u_run <= '0';                                       -- HALT
                    when others => null;   -- LD SELF (d_ld), ADD SUB (d_s), RSB NEGF (d_ns), OUT (below)
                end case;
                u_ir <= mc_q;
                u_ph <= "00";
            end if;
            -- OUT: the destination by its pre-decoded group (d_og is high on X only) and dst(2 downto 0)
            v_d := to_integer(unsigned(u_ir(14 downto 12)));
            u_wd <= u_acc(15 downto 0);    -- (read with the strobes, the clock after X)
            if d_og(0) = '1' then
                case v_d is
                    when 0      => e_c(to_integer(u_l)) <= u_acc(6 downto 0);
                    when 1      => e_r(to_integer(u_l)) <= u_acc(6 downto 0);
                    when 3      => e_qs(to_integer(u_l)) <= u_acc(6 downto 0);
                    when 4      => e_ks(to_integer(u_l)) <= u_acc(7 downto 0);
                    when 5      => e_gc <= u_acc(7 downto 0);
                    when 6      => e_gjc <= u_acc(6 downto 0);
                    when 7      => e_gr0 <= u_acc(7 downto 0);
                    when others => null;
                end case;
            end if;
            if d_og(1) = '1' then
                case v_d is
                    when 0      => e_ax <= u_acc(15 downto 0);
                    when 1      => e_bx <= u_acc(15 downto 0);
                    when 2      => e_af <= u_acc(15 downto 0);
                    when 3      => e_bf <= u_acc(15 downto 0);
                    when 4      => e_ry <= u_acc(15 downto 0);
                    when 5      => e_tio <= u_acc(15 downto 8);
                    when 6      => e_tc <= u_acc(15 downto 8);
                    when others => u_ws(0) <= '1';
                end case;
            end if;
            if d_og(2) = '1' then
                case v_d is
                    when 0      => u_ws(1) <= '1';
                    when 1      => u_ws(2) <= '1';
                    when 2      => u_ws(3) <= '1';
                    when 3      => u_ws(4) <= '1';
                    when 4      => u_ws(5) <= '1';
                    when 5      => u_ws(6) <= '1';
                    when 6      => e_nxa <= u_acc(5 downto 0);
                    when others => e_nya <= u_acc(8 downto 0);
                end case;
            end if;
            if d_og(3) = '1' then
                case v_d is
                    when 0      => e_fg <= u_acc(3 downto 0);
                    when 1      => e_kf <= u_acc(5 downto 0);
                    when 2      => e_gi <= u_acc(7 downto 0);
                    when 3      => e_kq <= u_acc(1 downto 0);
                    when 4      => e_tn <= signed(u_acc(6 downto 0));
                    when 5      => e_gon <= not u_acc(16);
                    when 6      => g_wm1 <= u_acc(11 downto 0);
                    when others => e_grs <= u_acc(2 downto 0);
                end case;
            end if;
            if d_og(4) = '1' then
                case v_d is
                    when 0      => e_gw <= u_acc(6 downto 0);
                    when 1      => e_gwd <= u_acc(7 downto 0);
                    when 2      => e_gls <= u_acc(1 downto 0);
                    when 3      => e_grf <= u_acc(0);
                    when others => null;
                end case;
            end if;
            if s_zone = '1' and s_zc = 100 then
                -- the field's run: fetch pc 0 behind a NOP
                u_run <= '1'; u_pc <= (others => '0'); u_ir <= (others => '0'); u_ph <= "01";
                u_mn <= (others => '0'); u_sn <= (others => '0'); u_mact <= '0'; u_x <= '0';
                d_og <= (others => '0'); u_mmld <= '0';
            end if;
        end if;
    end process p_cpu;

    p_urom : process(clk)
    begin
        if rising_edge(clk) then
            mc_q <= C_CU_MC(to_integer(u_pc));
            k_q  <= C_CU_KR(to_integer(u_ka));
            pr_q <= C_CU_PR(to_integer(u_ka));
        end if;
    end process p_urom;

    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            rf_q <= rf(to_integer(u_ka));
            if rf_we = '1' then rf(to_integer(u_ka)) <= std_logic_vector(u_acc(15 downto 0)); end if;
        end if;
    end process p_rf;

    -- the activation tables (written per field, read by the shared load pipeline)
    p_at : process(clk)
    begin
        if rising_edge(clk) then
            atb_q <= atb(to_integer(atb_ra));
            if at_we(0) = '1' then atb(to_integer(at_wa)) <= at_wd; end if;
            atc_q <= atc(to_integer(atc_ra));
            if at_we(1) = '1' then atc(to_integer(at_wa)) <= at_wd; end if;
            atm_q <= atm(to_integer(atm_ra));
            if at_we(2) = '1' then atm(to_integer(at_wa)) <= at_wd; end if;
        end if;
    end process p_at;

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
    -- [S] Source: camera luma ((Y >> 2) - 16), or Osc (the flash VCO's travelling bands, warped by the body
    -- noise), x 17, through two one-poles along the line: light (1/4 a pixel) and wide (1/32).  The aperture
    -- corrector L = h + (h - w) = 2 h - w opens the sacs; the codes are L / 128 (white ~31).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_d : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: sample
            if s_src = '1' then
                v_l := f_tri7(w_pf) & '0';
                s_lin <= v_l - shift_right(v_l, 3);
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav <= data_in.avid;
            -- 2: x 17 (239 x 17 < 4096)
            s_l18 <= resize(s_lin & "0000", 12) + resize(s_lin, 12);
            s_lav2 <= s_lav; s_lav3 <= s_lav2;
            -- 3: the poles (held in the blanking; the wide one starts each line from its first sample)
            if s_lav2 = '1' then
                v_d := signed(resize(s_l18, 15)) - signed(resize(s_h1, 15));
                v_d := signed(resize(s_h1, 15)) + shift_right(v_d, 2);
                s_h1 <= unsigned(v_d(11 downto 0));
                if s_lav3 = '0' then
                    s_w1 <= s_l18 & '0';
                else
                    v_d := signed(resize(s_l18 & '0', 15)) - signed(resize(s_w1, 15));
                    v_d := signed(resize(s_w1, 15)) + shift_right(v_d, 5);
                    s_w1 <= unsigned(v_d(12 downto 0));
                end if;
            end if;
            -- 4, 5: the aperture corrector and the codes
            s_al <= signed(resize(s_h1(11 downto 4) & '0', 10)) - signed(resize(s_w1(12 downto 5), 10));
            if s_al < 0 then s_alc <= (others => '0');
            elsif s_al > 255 then s_alc <= (others => '1');
            else s_alc <= unsigned(s_al(7 downto 0)); end if;
            s_cam <= s_alc(7 downto 3);
            s_camd <= s_h1(11 downto 7);
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [L] LINE STATE (the stage-T pixel): pixel counter from -20, the row DDAs, line 0, the run window
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_s : unsigned(9 downto 0);
        variable v_q : unsigned(7 downto 0);
        variable v_r : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            l_ev <= '0';
            if s_zgo = '1' then l_first <= '1'; end if;
            if av(C_T - 21) = '1' and av(C_T - 20) = '0' then
                -- the stage-T pixel is -21: the line starts
                l_x <= to_signed(-20, 13);
                l_ev <= '1';
                if l_first = '1' then
                    l_first <= '0'; l_line0 <= '1';
                    l_yf <= (others => '0');
                    v_s := resize(s_fyp, 10);
                    l_dn <= v_s(8 downto 6);
                    for L in 0 to 2 loop
                        l_yq(L) <= (others => '0'); l_yj(L) <= to_unsigned(4, 8);
                    end loop;
                else
                    l_line0 <= '0';
                    -- the row step worked out ahead (r_vs, r_vq, r_vr, r_vs2 below)
                    l_yf <= r_vs(5 downto 0);
                    for L in 0 to 2 loop
                        if r_vr(L)(8) = '0' then
                            l_yq(L) <= r_vr(L)(6 downto 0); l_yj(L) <= l_yj(L) + 1;
                        else
                            l_yq(L) <= r_vq(L)(6 downto 0);
                        end if;
                    end loop;
                    l_dn <= r_vs2;
                end if;
            elsif l_x /= 4095 then
                l_x <= l_x + 1;
            end if;
            -- ahead of the next line event: v_s = yf + step; per layer q = yq + rows, r = q - pitch; the step after
            v_s := resize(l_yf, 10) + resize(s_fyp, 10);
            r_vs <= v_s;
            v_s := resize(r_vs(5 downto 0), 10) + resize(s_fyp, 10);
            r_vs2 <= v_s(8 downto 6);
            for L in 0 to 2 loop
                v_q := resize(l_yq(L), 8) + resize(r_vs(8 downto 6), 8);
                r_vq(L) <= v_q;
                v_r := resize(r_vq(L), 9) - resize(e_r(L), 9);
                r_vr(L) <= v_r;
            end loop;
            l_end <= '0';
            if l_x = -5 then
                l_run <= '1';
            elsif l_run = '1' and av(42) = '0' and av(43) = '1' then     -- l_x = W + 16
                l_run <= '0'; l_end <= '1';
            end if;
            if l_ev = '1' then l_act <= '1'; elsif l_end = '1' then l_act <= '0'; end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- [N] VALUE NOISE NA.  A job hashes lattice rows j and j + 1 of a column and blends them with the smoothstep
    -- weight of the line's row fraction (a 6 x 4 product): three columns from the line's end (for the next line;
    -- the field's first line when the microcode writes the row), then one at each column crossing.  Per pixel a
    -- horizontal smoothstep between the two current columns.
    ---------------------------------------------------------------------------
    p_noise : process(clk)
        variable v_d  : signed(8 downto 0);
        variable v_v  : signed(10 downto 0);
        variable v_g0, v_g1, v_g2, v_g3 : signed(9 downto 0);
        variable v_c  : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            -- the field's drift and first row (microcode); each line's end steps the row and starts a job
            n_go <= u_ws(6) or l_end;
            if u_ws(3) = '1' then n_ox(15 downto 0) <= u_wd; end if;
            if u_ws(4) = '1' then n_ox(21 downto 16) <= u_wd(5 downto 0); end if;
            if u_ws(5) = '1' then n_ry(11 downto 0) <= u_wd(15 downto 4); end if;
            if u_ws(6) = '1' then n_ry(17 downto 12) <= u_wd(5 downto 0); end if;
            if l_end = '1' then n_ry <= n_ry + e_nya; end if;
            n_w4 <= f_ss4(n_ry(11 downto 6));

            -- issue: two rows a column
            n_t0(3) <= '0';
            if n_go = '1' then
                n_iq <= to_unsigned(3, 3); n_ic <= n_ox(21 downto 16); n_ir <= '0'; n_it <= "00";
                n_col <= n_ox(21 downto 16) + 2;
                p_fx <= n_ox(15 downto 4);
            elsif n_iq /= 0 then
                n_hin <= n_ic & (n_ry(17 downto 12) + ("00000" & n_ir));
                n_t0 <= '1' & n_ir & n_it;
                n_ir <= not n_ir;
                if n_ir = '1' then
                    n_ic <= n_ic + 1; n_it <= n_it + 1; n_iq <= n_iq - 1;
                end if;
            end if;
            -- P1: hash
            n_h <= f_h12(n_hin); n_t1 <= n_t0;
            -- P2: the pair; the difference (/ 8) and the weight
            n_t2 <= n_t1;
            if n_t1(2) = '0' then
                n_hlo <= n_h;
            else
                v_d := signed(resize(n_h, 9)) - signed(resize(n_hlo, 9));
                n_dq <= v_d(8 downto 3);
                n_w2 <= n_w4;
                n_hl3 <= n_hlo;
            end if;
            -- P3, P4: dq x w (gated operands)
            v_g0 := (others => '0'); v_g1 := (others => '0'); v_g2 := (others => '0'); v_g3 := (others => '0');
            if n_w2(0) = '1' then v_g0 := resize(n_dq, 10); end if;
            if n_w2(1) = '1' then v_g1 := shift_left(resize(n_dq, 10), 1); end if;
            if n_w2(2) = '1' then v_g2 := shift_left(resize(n_dq, 10), 2); end if;
            if n_w2(3) = '1' then v_g3 := shift_left(resize(n_dq, 10), 3); end if;
            n_p01 <= v_g0 + v_g1; n_p23 <= v_g2 + v_g3; n_t3 <= n_t2; n_hl4 <= n_hl3;
            n_p <= n_p01 + n_p23; n_t4 <= n_t3; n_hl5 <= n_hl4;

            -- the pixel side: step the column fraction; at a crossing shift the columns and fetch the next
            if l_act = '1' then
                v_c := resize(p_fx, 13) + resize(e_nxa, 13);
                p_fx <= v_c(11 downto 0);
                if v_c(12) = '1' then
                    p_v0 <= p_v1; p_v1 <= p_vn;
                    n_iq <= to_unsigned(1, 3); n_ic <= n_col + 1; n_ir <= '0'; n_it <= "10";
                    n_col <= n_col + 1;
                end if;
            end if;
            -- P5: value = low + product / 2, to its column register
            v_v := signed(resize(n_hl5, 11)) + resize(shift_right(n_p, 1), 11);
            if v_v < 0 then v_v := (others => '0'); end if;   -- (never above the higher sample)
            if n_t4(3) = '1' and n_t4(2) = '1' then
                case n_t4(1 downto 0) is
                    when "00"   => p_v0 <= unsigned(v_v(7 downto 0));
                    when "01"   => p_v1 <= unsigned(v_v(7 downto 0));
                    when others => p_vn <= unsigned(v_v(7 downto 0));
                end case;
            end if;
            -- the blend: v0 + ((v1 - v0) / 8 x w) / 2
            p_w <= f_ss4(p_fx(11 downto 6));
            v_d := signed(resize(p_v1, 9)) - signed(resize(p_v0, 9));
            p_dq <= v_d(8 downto 3);
            p_v0d <= p_v0;
            v_g0 := (others => '0'); v_g1 := (others => '0'); v_g2 := (others => '0'); v_g3 := (others => '0');
            if p_w(0) = '1' then v_g0 := resize(p_dq, 10); end if;
            if p_w(1) = '1' then v_g1 := shift_left(resize(p_dq, 10), 1); end if;
            if p_w(2) = '1' then v_g2 := shift_left(resize(p_dq, 10), 2); end if;
            if p_w(3) = '1' then v_g3 := shift_left(resize(p_dq, 10), 3); end if;
            p_s01 <= v_g0 + v_g1; p_s23 <= v_g2 + v_g3; p_v0e <= p_v0d;
            v_v := signed(resize(p_v0e, 11)) + resize(shift_right(p_s01 + p_s23, 1), 11);
            if v_v < 0 then v_v := (others => '0'); end if;
            na <= unsigned(v_v(7 downto 0));
        end if;
    end process p_noise;

    ---------------------------------------------------------------------------
    -- [W] WAVE VCOs.  Bands: a phase ramp along K1's direction; Rings: octagon radius + twice the angle round
    -- K1's centre (a two-armed spiral); both warped by NA and moved by K5, through the cloud shape.  The flash
    -- wave (P12 above 55 %), and the film tilt (the flash ramp x 4 + its own offset).
    ---------------------------------------------------------------------------
    th_ra <= w_n5y & w_n5x;
    p_th : process(clk)
    begin
        if rising_edge(clk) then
            th_q <= C_CU_TH(to_integer(th_ra));
        end if;
    end process p_th;

    p_wave : process(clk)
        variable v_a  : unsigned(15 downto 0);
        variable v_m  : unsigned(9 downto 0);
        variable v_th : unsigned(5 downto 0);
        variable v_t4 : unsigned(5 downto 0);
        variable v_ph : unsigned(7 downto 0);
        variable v_f, v_g : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if l_ev = '1' then
                w_ba <= w_bb; w_bb <= w_bb + e_bx;
                w_fa <= w_fb; w_fb <= w_fb + e_bf;
                w_uy <= w_uy + e_ry;
            elsif l_act = '1' then
                w_ba <= w_ba + e_ax;
                w_fa <= w_fa + e_af;
            end if;
            -- the field's starts, written by the microcode in the vblank
            if u_ws(0) = '1' then w_bb <= u_wd; end if;
            if u_ws(1) = '1' then w_fb <= u_wd; end if;
            if u_ws(2) = '1' then w_uy <= u_wd; end if;
            -- the warp, NA x 96 / 65536 turn (~3/8 NA in turns Q8); the phases are summed in their top byte
            w_wp <= resize(na(7 downto 2), 8) + resize(na(7 downto 3), 8);
            w_pb <= w_ba(15 downto 8) + w_wp;
            w_pf <= w_fa(15 downto 8) + w_wp;
            w_pt <= w_fa(13 downto 6) + e_tio + w_wp;
            -- rings R1: |x|, |y| (turns Q12 -> Q9, one's complement)
            w_sx <= w_ba(15); w_sy <= w_uy(15);
            if w_ba(15) = '1' then v_a := not w_ba; else v_a := w_ba; end if;
            w_ax <= v_a(14 downto 5);
            if w_uy(15) = '1' then v_a := not w_uy; else v_a := w_uy; end if;
            w_ay <= v_a(14 downto 5);
            -- R2: the octagon radius; both normalised to 5 bits for the angle table
            w_r <= f_oct10(w_ax, w_ay);
            v_m := w_ax or w_ay;
            if v_m(9 downto 8) /= "00" then w_n5x <= w_ax(9 downto 5); w_n5y <= w_ay(9 downto 5);
            elsif v_m(7 downto 6) /= "00" then w_n5x <= w_ax(7 downto 3); w_n5y <= w_ay(7 downto 3);
            elsif v_m(5 downto 4) /= "00" then w_n5x <= w_ax(5 downto 1); w_n5y <= w_ay(5 downto 1);
            else w_n5x <= w_ax(4 downto 0); w_n5y <= w_ay(4 downto 0); end if;
            w_sx2 <= w_sx; w_sy2 <= w_sy;
            -- R3: the table read; R4: the angle by quadrant (1/64 turn), the spiral's phase
            w_r2 <= w_r; w_sx3 <= w_sx2; w_sy3 <= w_sy2;
            v_t4 := resize(unsigned(th_q), 6);
            if (w_sx3 xor w_sy3) = '1' then v_th := 0 - v_t4; else v_th := v_t4; end if;
            if w_sx3 = '1' then v_th := v_th + 32; end if;
            w_pr <= (w_r2(6 downto 0) & '0') + (v_th(4 downto 0) & "000") + w_wp + e_tc;
            -- the cloud code (bands or rings), the flash (x gain), the tilt
            if s_s7 = '0' then v_ph := w_pb; else v_ph := w_pr; end if;
            w_cl6 <= to_unsigned(C_CU_CL(to_integer(v_ph(7 downto 2))), 6);
            cl5 <= w_cl6(5 downto 1);
            w_flr <= to_unsigned(C_CU_FL(to_integer(w_pf(7 downto 2))), 4);
            v_f := (others => '0'); v_g := (others => '0');
            if e_fg(0) = '1' then v_f := resize(w_flr, 8); end if;
            if e_fg(1) = '1' then v_g := resize(w_flr & '0', 8); end if;
            w_f01 <= v_f + v_g;
            v_f := (others => '0'); v_g := (others => '0');
            if e_fg(2) = '1' then v_f := resize(w_flr & "00", 8); end if;
            if e_fg(3) = '1' then v_g := resize(w_flr & "000", 8); end if;
            w_f23 <= v_f + v_g;
            v_f := w_f01 + w_f23;
            w_fl4 <= v_f(7 downto 4);
            fl4 <= w_fl4;
            w_sn <= f_sin4(w_pt(7 downto 2));
        end if;
    end process p_wave;

    ---------------------------------------------------------------------------
    -- [E] THE THREE DOT GENERATORS.  A layer's column trigger posts a request (brown: two, rows ja and ja + 1);
    -- one request a clock is granted into the shared pipeline (brown a, brown b, yellow, red), which works out
    -- the cell (row bracket, hash, jitter), its radius (stored, or live on line 0: activation from the three
    -- tables less the flash) and the squares, and installs it in the layer's evaluator straight from its last
    -- stage, 11 + wait clocks after the trigger (dx carries the wait).  On a row's last line, the next request
    -- captures the radius one row ahead (column centre).
    ---------------------------------------------------------------------------
    atb_ra <= q_t(0) & r_n;
    atc_ra <= q_t(0) & r_cl;
    atm_ra <= q_t(0) & r_cam;
    p_ja_c <= l_yj(to_integer(q_t(3))) - 1 when p_t < 0 else l_yj(to_integer(q_t(3)));
    p_jb <= p_ja_c + ("0000000" & q_b(3));
    -- column c = pk, row r = p_jb, interleaved: (c6^r5) c5 r2 c2 r4 c4 r1 c1 r3 c3 r0 c0
    ha_in <= ((pk(3)(6) xor p_jb(5)) & pk(3)(5) & p_jb(2) & pk(3)(2) & p_jb(4) & pk(3)(4) & p_jb(1) & pk(3)(1)
              & p_jb(3) & pk(3)(3) & p_jb(0) & pk(3)(0)) xor C_HL(to_integer(q_t(3)));
    p_rp4 <= p_ja(0) xor q_b(4);
    sqy_ra <= unsigned(p_dy(7 downto 0));
    sqx_ra <= unsigned(p_dx(7 downto 0));
    tk_ra  <= q_t(6) & p_R;
    p_d8   <= resize(sqx_f, 15) + resize(sqy_f2, 15);

    p_tk : process(clk)
    begin
        if rising_edge(clk) then
            tk_q <= tk(to_integer(tk_ra));
            if tw_we = '1' then tk(to_integer(tw_wa)) <= tw_wd; end if;
        end if;
    end process p_tk;
    p_sq : process(clk)
    begin
        if rising_edge(clk) then
            sqx_q <= C_SQ(to_integer(sqx_ra));
            sqy_q <= C_SQ(to_integer(sqy_ra));
        end if;
    end process p_sq;

    p_eng : process(clk)
        variable v_l  : integer range 0 to 2;
        variable v_c  : unsigned(6 downto 0);
        variable v_q  : unsigned(7 downto 0);
        variable v_t  : signed(8 downto 0);
        variable v_g0, v_g1 : unsigned(9 downto 0);
        variable v_e  : unsigned(5 downto 0);
        variable v_n8 : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- grant one request a clock: brown a, brown b, yellow, red; each carries how long it waited
            q_v(0) <= '0'; q_b(0) <= '0'; v_l := 0;
            if pq_a(2) = '1' then
                v_l := 2; q_v(0) <= '1'; pq_a(2) <= '0'; q_w(0) <= pq_w(2);
            elsif pq_b = '1' then
                v_l := 2; q_v(0) <= '1'; q_b(0) <= '1'; pq_b <= '0'; q_w(0) <= pq_wb;
            elsif pq_a(0) = '1' then
                v_l := 0; q_v(0) <= '1'; pq_a(0) <= '0'; q_w(0) <= pq_w(0);
            elsif pq_a(1) = '1' then
                v_l := 1; q_v(0) <= '1'; pq_a(1) <= '0'; q_w(0) <= pq_w(1);
            end if;
            q_t(0) <= to_unsigned(v_l, 2);
            pk(0) <= pq_k(v_l); psel(0) <= pq_sel(v_l); pl0(0) <= l_line0;
            -- the body mottle: brown NA; yellow and red NA folded twice, in opposite halves
            case v_l is
                when 0      => v_n8 := na(6 downto 0) & '0';
                when 1      => v_n8 := (not na(6)) & na(5 downto 0) & '0';
                when others => v_n8 := na;
            end case;
            if v_l = 2 then r_n <= na(7 downto 3); else r_n <= f_tri7(v_n8)(6 downto 2); end if;
            r_cl <= cl5; r_cam <= s_cam; r_fl <= fl4;
            -- waits (saturating), then new requests (a new request wins)
            for L in 0 to 2 loop
                if pq_w(L) /= 3 then pq_w(L) <= pq_w(L) + 1; end if;
            end loop;
            if pq_wb /= 3 then pq_wb <= pq_wb + 1; end if;
            for L in 0 to 2 loop
                if g_go(L) = '1' then
                    pq_a(L) <= '1'; pq_w(L) <= "01";
                    if L = 2 then pq_b <= '1'; pq_wb <= "01"; end if;
                    -- columns e_ks, e_ks + 1, then one more at each crossing
                    if l_x = -20 then pq_k(L) <= e_ks(L); else pq_k(L) <= pq_k(L) + 1; end if;
                    if l_x = -20 then
                        pq_sel(L) <= "01";
                    elsif l_x = -12 then
                        pq_sel(L) <= "10";
                    else
                        pq_sel(L) <= "00";
                    end if;
                end if;
            end loop;
            q_v(1 to 8) <= q_v(0 to 7); q_t(1 to 8) <= q_t(0 to 7); q_b(1 to 8) <= q_b(0 to 7);
            q_w(1 to 8) <= q_w(0 to 7);
            pl0(1 to 8) <= pl0(0 to 7); pk(1 to 8) <= pk(0 to 7); psel(1 to 5) <= psel(0 to 4);

            -- s0: the column's phase; the activation tables are read; the flash term (fl x e_kf)
            p_ph <= f_phi(pk(0)(5 downto 0));
            v_g0 := (others => '0'); v_g1 := (others => '0');
            if r_fl(2) = '1' then v_g0 := resize(e_kf & "00", 10); end if;
            if r_fl(3) = '1' then v_g1 := resize(e_kf & "000", 10); end if;
            a_f23 <= v_g0 + v_g1;
            -- s1: row offset P = phase x e_r / 8; table data to fabric
            v_c := e_r(to_integer(q_t(1)));
            v_q := (others => '0');
            if p_ph(0) = '1' then v_q := resize(v_c(6 downto 3), 8); end if;
            if p_ph(1) = '1' then v_q := v_q + resize(v_c(6 downto 2), 8); end if;
            if p_ph(2) = '1' then v_q := v_q + resize(v_c(6 downto 1), 8); end if;
            p_P <= v_q;
            a_b1 <= unsigned(atb_q(5 downto 0)); a_c1 <= unsigned(atc_q(5 downto 0)); a_m1 <= unsigned(atm_q(5 downto 0));
            a_fk <= a_f23;
            -- s2: t = yq - P; base + cloud; camera - flash; the pending capture of this layer
            p_t <= signed(resize(l_yq(to_integer(q_t(2))), 9)) - signed(resize(p_P, 9));
            a_s2 <= resize(a_b1, 7) + resize(a_c1, 7);
            a_m2 <= signed(resize(a_m1, 9)) - signed(resize(a_fk(9 downto 3), 9));
            p_cap(3) <= nx_cap(to_integer(q_t(2))) and q_v(2) and not q_b(2);
            p_ck(3) <= nx_ck(to_integer(q_t(2))); p_cj(3) <= nx_cj(to_integer(q_t(2)));
            -- s3: the bracket: row ja and t' (y below ja's nominal centre); the cell's hash
            v_c := e_r(to_integer(q_t(3)));
            if p_t < 0 then
                v_t := p_t + signed(resize(v_c, 9));
                p_ja <= l_yj(to_integer(q_t(3))) - 1;
            else
                v_t := p_t;
                p_ja <= l_yj(to_integer(q_t(3)));
            end if;
            p_tp <= unsigned(v_t(7 downto 0));
            -- the install offset: first column (qs - 16), second (qs - 8 - c), else -c; plus the wait - 1
            case psel(3) is
                when "01"   => p_qa <= signed(resize(e_qs(to_integer(q_t(3))), 9)) - 17 + signed(resize(q_w(3), 9));
                when "10"   => p_qa <= signed(resize(e_qs(to_integer(q_t(3))), 9)) - 9 + signed(resize(q_w(3), 9));
                when others => p_qa <= signed(resize(q_w(3), 9)) - 1;
            end case;
            if psel(3) = "01" then p_qc <= (others => '0'); else p_qc <= e_c(to_integer(q_t(3))); end if;
            a_s3 <= signed(resize(a_s2, 10)) + resize(a_m2, 10);
            ha_1 <= ha_in + rotate_left(ha_in, 5);
            p_cap(4) <= p_cap(3); p_ck(4) <= p_ck(3); p_cj(4) <= p_cj(3);
            -- s4: dy; the stored radius is read; this column's capture (cell-a requests)
            v_l := to_integer(q_t(4));
            v_c := e_r(v_l);
            if q_b(4) = '0' then
                if v_l = 2 then v_c := (others => '0'); else v_c := '0' & v_c(6 downto 1); end if;
            end if;
            p_dy <= signed(resize(p_tp, 9)) - signed(resize(v_c, 9));
            if q_v(4) = '1' and q_b(4) = '0' then
                v_q := p_tp + resize(l_dn, 8);
                if v_q >= resize(e_r(v_l), 8) then nx_cap(v_l) <= '1'; else nx_cap(v_l) <= '0'; end if;
                nx_ck(v_l) <= pk(4);
                if v_l = 2 then nx_cj(v_l) <= p_ja + 2; else nx_cj(v_l) <= p_ja + 1; end if;
            end if;
            if a_s3 < 0 then a_act <= (others => '0');
            elsif a_s3 > 63 then a_act <= (others => '1');
            else a_act <= unsigned(a_s3(5 downto 0)); end if;
            ha_2 <= f_hr(ha_1);
            p_bx <= p_qa - signed(resize(p_qc, 9));
            p_rp(5) <= p_rp4;
            p_cap(5) <= p_cap(4); p_ck(5) <= p_ck(4); p_cj(5) <= p_cj(4);
            -- s5: dx at the install pixel; the radius (live on line 0, else stored); the capture's radius
            v_l := to_integer(q_t(5));
            if v_l = 2 then v_c := e_c(v_l); else v_c := '0' & e_c(v_l)(6 downto 1); end if;
            p_dx <= p_bx + f_jq(f_jm(ha_2(2 downto 0)), v_c);    -- (the centre moves by minus the jitter)
            v_e := f_rs(a_act, ha_2(4 downto 3));
            p_R0 <= v_e;
            if pl0(5) = '1' then p_R <= v_e; else p_R <= unsigned(cs_q(v_l)(5 downto 0)); end if;
            p_Rc <= f_rs(a_act, ha_2(7) & ha_2(0));
            p_kv <= ha_2(6 downto 5);
            p_rp(6) <= p_rp(5);
            p_cap(6) <= p_cap(5); p_ck(6) <= p_ck(5); p_cj(6) <= p_cj(5);
            -- s6: squares and T1K are read; the capture is written (by the layer)
            p_dx7 <= p_dx; p_kv7 <= p_kv; p_R07 <= p_R0; p_rp(7) <= p_rp(6);
            sqy_f <= unsigned(sqy_q);
            -- s7: data to fabric; the line-0 write (by the layer)
            sqx_f <= unsigned(sqx_q); sqy_f2 <= sqy_f; tk_f <= tk_q;
            p_dx8 <= p_dx7; p_kv8 <= p_kv7;
            -- s8: d^2 = dx^2 + dy^2 (p_d8) to the layer's holding registers
        end if;
    end process p_eng;

    g_lay : for L in 0 to 2 generate
        constant NE : integer := 2 + 2 * (L / 2);   -- evaluators: 2, 2, 4
        constant NC : integer := 1 + (L / 2);       -- cells per column: 1, 1, 2
        constant DW : integer := 12 + 2 * (L / 2);  -- d^2 width
        constant XW : integer := 7 + (L / 2);       -- dx width
        signal cs : t_cs := (others => (others => '0'));
        attribute no_rw_check of cs : signal is true;
        signal cs_ra, cs_wa : unsigned(8 downto 0) := (others => '0');
        signal cs_wd : std_logic_vector(7 downto 0) := (others => '0');
        signal cs_we : std_logic := '0';
        signal iq : unsigned(6 downto 0) := (others => '0');
        type t_ed is array (0 to NE - 1) of unsigned(DW - 1 downto 0);
        type t_ex is array (0 to NE - 1) of signed(XW - 1 downto 0);
        type t_et is array (0 to NE - 1) of unsigned(11 downto 0);
        type t_ek is array (0 to NE - 1) of unsigned(4 downto 0);
        signal ev_d : t_ed := (others => (others => '1'));
        signal ev_x : t_ex := (others => (others => '0'));
        signal ev_t : t_et := (others => (others => '0'));
        signal ev_k, ev_o : t_ek := (others => (others => '0'));
        signal ev_h : std_logic_vector(0 to NE - 1) := (others => '0');
        signal ev_s0, ev_s1 : unsigned(5 downto 0) := (others => '0');
        signal ev_k0 : std_logic := '0';

        function f_kv(k : std_logic_vector(3 downto 0); s : unsigned(1 downto 0)) return unsigned is
            variable a : unsigned(4 downto 0);
        begin
            a := resize(unsigned(k), 5);
            case s is
                when "00"   => return a - resize(a(4 downto 2), 5);
                when "11"   => return a + resize(a(4 downto 2), 5);
                when others => return a;
            end case;
        end function;
    begin
        p_ram : process(clk)
        begin
            if rising_edge(clk) then
                cs_q(L) <= cs(to_integer(cs_ra));
                if cs_we = '1' then cs(to_integer(cs_wa)) <= cs_wd; end if;
            end if;
        end process p_ram;

        -- the cell store: reads at s4; writes at s6 (capture) and s7 (line 0)
        cs_ra <= p_rp4 & pk(4);
        cs_we <= '1' when (q_v(6) = '1' and q_t(6) = L and p_cap(6) = '1')
                       or (q_v(7) = '1' and q_t(7) = L and pl0(7) = '1') else '0';
        cs_wa <= (p_cj(6)(0) & p_ck(6)) when (q_v(6) = '1' and q_t(6) = L and p_cap(6) = '1')
                 else (p_rp(7) & pk(7));
        cs_wd <= ("00" & std_logic_vector(p_Rc)) when (q_v(6) = '1' and q_t(6) = L and p_cap(6) = '1')
                 else ("00" & std_logic_vector(p_R07));

        -- the column DDA and the triggers (the stage-T pixel)
        g_go(L) <= '1' when l_x = -20 or l_x = -12 or (l_run = '1' and iq = 0 and l_x /= -4) else '0';
        p_dda : process(clk)
            variable v_s : signed(DW downto 0);
            variable v_c3, v_c1, v_c0 : boolean;
        begin
            if rising_edge(clk) then
                if l_x = -5 then
                    iq <= e_qs(L);
                elsif iq + 1 = e_c(L) then
                    iq <= (others => '0');
                else
                    iq <= iq + 1;
                end if;
                -- the evaluators (slot = column parity; brown: cells a, b): install from the shared pipeline's
                -- last stage, or step d^2 by 2 dx + 1
                for e in 0 to NE - 1 loop
                    if q_v(8) = '1' and q_t(8) = L and pk(8)(0) = to_unsigned(e / NC, 1)(0)
                       and (NC = 1 or q_b(8) = to_unsigned(e mod NC, 1)(0)) then
                        if p_d8 >= 2 ** DW then ev_d(e) <= (others => '1'); else ev_d(e) <= p_d8(DW - 1 downto 0); end if;
                        ev_x(e) <= resize(p_dx8, XW);
                        ev_t(e) <= unsigned(tk_f(15 downto 4));
                        ev_k(e) <= f_kv(tk_f(3 downto 0), p_kv8);
                    else
                        v_s := signed(resize(ev_d(e), DW + 1)) + resize(signed(ev_x(e) & '1'), DW + 1);
                        ev_d(e) <= unsigned(v_s(DW - 1 downto 0));
                        ev_x(e) <= ev_x(e) + 1;
                    end if;
                -- grade: core (u < 0.35) 1.5 K, body (u < 0.71) 0.5 K, rim pile-up K (each test only as wide as
                -- its threshold, the bits above it zero-tested)
                    v_c3 := f_zhi(ev_d(e), 9) and ev_d(e)(8 downto 0) < ev_t(e)(11 downto 3);
                    v_c1 := f_zhi(ev_d(e), 11) and ev_d(e)(10 downto 0) < ev_t(e)(11 downto 1);
                    v_c0 := f_zhi(ev_d(e), 12) and ev_d(e)(11 downto 0) < ev_t(e);
                    if v_c3 then
                        ev_o(e) <= ev_k(e) + resize(ev_k(e)(4 downto 1), 5);
                    elsif v_c1 then
                        ev_o(e) <= resize(ev_k(e)(4 downto 1), 5);
                    elsif v_c0 then
                        ev_o(e) <= ev_k(e);
                    else
                        ev_o(e) <= (others => '0');
                    end if;
                    if v_c0 then ev_h(e) <= '1'; else ev_h(e) <= '0'; end if;
                end loop;
                -- the layer's density (Keyed: a flat disc wherever a sac covers)
                if NE = 4 then
                    ev_s0 <= resize(ev_o(0), 6) + resize(ev_o(1), 6);
                    ev_s1 <= resize(ev_o(2 mod NE), 6) + resize(ev_o(3 mod NE), 6);
                    if ev_h /= (ev_h'range => '0') then ev_k0 <= '1'; else ev_k0 <= '0'; end if;
                else
                    ev_s0 <= resize(ev_o(0), 6) + resize(ev_o(1), 6);
                    ev_s1 <= (others => '0');
                    if ev_h /= (ev_h'range => '0') then ev_k0 <= '1'; else ev_k0 <= '0'; end if;
                end if;
                if s_s10 = '1' then
                    if ev_k0 = '1' then ly_d(L) <= to_unsigned(C_KF(L), 7); else ly_d(L) <= (others => '0'); end if;
                else
                    ly_d(L) <= resize(ev_s0, 7) + resize(ev_s1, 7);
                end if;
            end if;
        end process p_dda;
    end generate g_lay;

    ---------------------------------------------------------------------------
    -- [K] THE SKIN UNDER THE PIGMENT.  Film thickness (film codes of 10 nm): the skin's rest + a slow drift +
    -- the tilted travelling sine + NA + the camera's light blur.  Iridophore weight: NA's patches x the gain,
    -- blazed by the flash.  The spot grid: one jittered cell per pixel, octagon distance to its centre;
    -- leucophores (spot + halo, masked where NA is lowest) or, on Reef, rings (blue band + dark rim).
    ---------------------------------------------------------------------------
    p_skin : process(clk)
        variable v_t : signed(8 downto 0);
        variable v_g0, v_g1 : unsigned(7 downto 0);
        variable v_n : unsigned(7 downto 0);
        variable v_a : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            k_tn1 <= resize(e_tn, 8) + resize(w_sn, 8);
            k_nt <= resize(na(7 downto 6), 4) + resize(na(7 downto 7), 4);
            case to_integer(e_kq) is
                when 1      => k_ct <= resize(s_camd(4 downto 4), 4);
                when 2      => k_ct <= resize(s_camd(4 downto 3), 4);
                when 3      => k_ct <= resize(s_camd(4 downto 3), 4) + resize(s_camd(4 downto 4), 4);
                when others => k_ct <= (others => '0');
            end case;
            v_t := resize(k_tn1, 9) + signed(resize(k_nt, 9)) + signed(resize(k_ct, 9));
            if v_t < 0 then k_tn <= (others => '0');
            elsif v_t > 31 then k_tn <= (others => '1');
            else k_tn <= unsigned(v_t(4 downto 0)); end if;
            -- iridophore weight
            if na < 92 then
                k_r4 <= (others => '0');
            elsif na >= 152 then
                k_r4 <= (others => '1');
            else
                v_a := na - 92;
                k_r4 <= v_a(5 downto 2);
            end if;
            v_g0 := (others => '0'); v_g1 := (others => '0');
            if e_gi(4) = '1' then v_g0 := resize(k_r4, 8); end if;
            if e_gi(5) = '1' then v_g1 := resize(k_r4 & '0', 8); end if;
            k_i01 <= v_g0 + v_g1;
            v_g0 := (others => '0'); v_g1 := (others => '0');
            if e_gi(6) = '1' then v_g0 := resize(k_r4 & "00", 8); end if;
            if e_gi(7) = '1' then v_g1 := resize(k_r4 & "000", 8); end if;
            k_i23 <= v_g0 + v_g1;
            if c_skin /= 3 then k_fl2 <= fl4(3 downto 2); else k_fl2 <= "00"; end if;
            v_n := k_i01 + k_i23;
            if k_fl2 > v_n(7 downto 6) then k_iw <= k_fl2; else k_iw <= v_n(7 downto 6); end if;
            -- leucophores everywhere but the lowest quarter of NA: over the iridophore patches too, where they show
            if na(7 downto 6) /= "00" then k_lm <= '1'; else k_lm <= '0'; end if;
            if e_grf = '1' then g_msk <= e_gon; else g_msk <= e_gon and k_lm; end if;
        end if;
    end process p_skin;

    p_grid : process(clk)
        variable v_y : unsigned(14 downto 0);
        variable v_c : unsigned(14 downto 0);
        variable v_w : unsigned(15 downto 0);
        variable v_a : signed(8 downto 0);
        variable v_r : unsigned(7 downto 0);
        variable v_e : signed(10 downto 0);
        variable v_ab : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- the next row step worked out ahead (settles 2 clocks after g_y changes; l_end is a line apart)
            v_c := resize(e_gc & "000000", 15);
            v_y := resize(g_y, 15) + resize(s_fyp, 15);
            g_ny <= v_y;
            v_w := resize(g_ny, 16) - resize(v_c, 16);
            g_nw <= v_w;
            if s_zgo = '1' then
                g_y <= (others => '0'); g_j <= (others => '0'); g_k <= (others => '1');
            elsif l_end = '1' then
                if g_nw(15) = '0' then
                    g_y <= g_nw(13 downto 0); g_j <= g_j + 1;
                else
                    g_y <= g_ny(13 downto 0);
                end if;
                g_k <= (others => '1');
            elsif l_ev = '1' then
                g_x <= (others => '0'); g_k <= (others => '0');
                g_cx <= g_cxn; g_cy <= g_cyn; g_r <= g_rn;
            elsif l_act = '1' then
                if g_x + 1 = e_gc then
                    g_x <= (others => '0'); g_k <= g_k + 1;
                    g_cx <= g_cxn; g_cy <= g_cyn; g_r <= g_rn;
                else
                    g_x <= g_x + 1;
                end if;
            end if;
            -- the next cell: hash, centre (c / 2 + jitter) and radius
            g_hin <= ((g_k + 1) & g_j) xor x"3B1";
            g_hn <= f_h12(g_hin);
            v_a := signed(resize(e_gc(7 downto 1), 9));
            g_cxn <= v_a + f_jq(f_jm(g_hn(2 downto 0)), e_gjc);
            g_cyn <= v_a + f_jq(f_jm(g_hn(5 downto 3)), e_gjc);
            v_r := e_gr0;
            if g_hn(6) = '1' then v_r := v_r + resize(e_grs, 8); end if;
            if g_hn(7) = '1' then v_r := v_r + resize(e_grs & '0', 8); end if;
            g_rn <= v_r;
            -- this pixel: offsets, |offsets| (px Q1), octagon distance, distance from the radius
            g_dx <= signed(resize(g_x, 9)) - g_cx;
            g_dy <= signed(resize(g_y(13 downto 6), 9)) - g_cy;
            g_r1 <= g_r;
            if g_dx < 0 then v_a := -g_dx; else v_a := g_dx; end if;
            g_ax <= unsigned(v_a(7 downto 0)) & '0';
            if g_dy < 0 then v_a := -g_dy; else v_a := g_dy; end if;
            g_ay <= unsigned(v_a(7 downto 0)) & '0';
            g_r2 <= g_r1;
            g_d <= f_oct9(g_ax, g_ay);
            g_r3 <= g_r2;
            v_e := signed(resize(g_d, 11)) - signed(resize(g_r3, 11));
            g_e <= v_e;
            if e_grf = '0' then
                if g_e < 0 then g_in <= '1'; else g_in <= '0'; end if;
                -- the halo (the skin brightened round the spot): e_gwd px Q1 wide
                if g_e < signed(resize(e_gwd, 11)) then g_out <= '1'; else g_out <= '0'; end if;
            else
                if g_e < 0 then v_ab := unsigned(-g_e(9 downto 0)); else v_ab := unsigned(g_e(9 downto 0)); end if;
                if v_ab < resize(e_gw, 10) then g_in <= '1'; else g_in <= '0'; end if;
                if v_ab < resize(e_gwd, 10) then g_out <= '1'; else g_out <= '0'; end if;
            end if;
        end if;
    end process p_grid;

    ---------------------------------------------------------------------------
    -- [P] COLOUR (stages 40 .. 52): pigment densities per layer and the base density (film) from ROM, the
    -- leucophores lift the base, the dye law (Reflected: twice through the pigment; Backlit: once), one exp
    -- table per channel, RGB -> YUV (luma scaled 13 / 16 toward black, white ~776, for HD HDMI)
    ---------------------------------------------------------------------------
    pa0_ra <= c_skin & ly_d(0)(5 downto 0) when ly_d(0)(6) = '0' else c_skin & "111111";
    pa1_ra <= c_skin & ly_d(1)(5 downto 0) when ly_d(1)(6) = '0' else c_skin & "111111";
    pa2_ra <= c_skin & ly_d(2)(5 downto 0) when ly_d(2)(6) = '0' else c_skin & "111111";
    tf_ra  <= c_skin & k_iw & k_tn;

    p_crom : process(clk)
    begin
        if rising_edge(clk) then
            pa0_q <= C_CU_PA0(to_integer(pa0_ra));
            pa1_q <= C_CU_PA1(to_integer(pa1_ra));
            pa2_q <= C_CU_PA2(to_integer(pa2_ra));
            tf_q  <= C_CU_TF(to_integer(tf_ra));
            ex0_q <= C_CU_EX(to_integer(c_tot(0)));
            ex1_q <= C_CU_EX(to_integer(c_tot(1)));
            ex2_q <= C_CU_EX(to_integer(c_tot(2)));
        end if;
    end process p_crom;

    p_col : process(clk)
        variable v_t : unsigned(9 downto 0);
        variable v_b : unsigned(4 downto 0);
        variable v_c : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 42: ROM data to fabric
            c_pa0 <= pa0_q; c_pa1 <= pa1_q; c_pa2 <= pa2_q; c_tf <= tf_q;
            f_in(41) <= g_in and g_msk; f_out(41) <= g_out and g_msk;
            f_in(42 to 51) <= f_in(41 to 50); f_out(42 to 51) <= f_out(41 to 50);
            -- 43: pigment (1/16 decade) and base (1/32 decade) per channel; the leucophore spot and halo
            for c in 0 to 2 loop
                c_pig(c) <= resize(unsigned(c_pa0(14 - 5 * c downto 10 - 5 * c)), 7)
                            + resize(unsigned(c_pa1(14 - 5 * c downto 10 - 5 * c)), 7)
                            + resize(unsigned(c_pa2(14 - 5 * c downto 10 - 5 * c)), 7);
                v_b := unsigned(c_tf(14 - 5 * c downto 10 - 5 * c));
                if e_grf = '0' and f_in(42) = '1' then
                    case to_integer(e_gls) is
                        when 3      => v_b := shift_right(v_b, 3);
                        when 2      => v_b := shift_right(v_b, 2);
                        when 1      => v_b := shift_right(v_b, 1);
                        when others => null;
                    end case;
                elsif e_grf = '0' and f_out(42) = '1' then
                    v_b := v_b - shift_right(v_b, 2);
                end if;
                c_bas(c) <= v_b;
            end loop;
            -- 44: total density (1/64 decade)
            for c in 0 to 2 loop
                if s_s9 = '0' then
                    v_t := resize(c_bas(c) & '0', 10) + resize(c_pig(c) & "000", 10);
                else
                    v_t := resize(c_pig(c) & "00", 10) + resize(c_bas(c)(4 downto 1), 10);
                    case c is
                        when 0      => v_t := v_t + C_TINT_R;
                        when 1      => v_t := v_t + C_TINT_G;
                        when others => v_t := v_t + C_TINT_B;
                    end case;
                end if;
                if e_grf = '1' and f_out(43) = '1' then v_t := v_t + 52; end if;
                if v_t > 255 then c_tot(c) <= (others => '1'); else c_tot(c) <= v_t(7 downto 0); end if;
            end loop;
            -- 45: exp tables; 46: to fabric
            c_xr <= unsigned(ex0_q); c_xg <= unsigned(ex1_q); c_xb <= unsigned(ex2_q);
            -- 47: 5 R + 2 B, 9 G
            c_a1 <= resize(c_xr, 12) + resize(c_xr & "00", 12) + resize(c_xb & '0', 12);
            c_a2 <= resize(c_xg, 12) + resize(c_xg & "000", 12);
            c_r16 <= c_xr & "0000"; c_b16 <= c_xb & "0000";
            -- 48: 16 Y'
            c_ys <= c_a1 + c_a2; c_r16b <= c_r16; c_b16b <= c_b16;
            -- 49: luma 64 + 0.2148 x 16 Y' (876 / 255 / 16 x 13 / 16: the output's luma scaling, folded in);
            -- colour differences x 16
            c_y10 <= to_unsigned(64, 11) + resize(c_ys(11 downto 2), 11) - resize(c_ys(11 downto 5), 11)
                     - resize(c_ys(11 downto 8), 11);
            c_db <= signed(resize(c_b16b, 13)) - signed(resize(c_ys, 13));
            c_dr <= signed(resize(c_r16b, 13)) - signed(resize(c_ys, 13));
            -- 50: Cb = 512 + 1.98 (B - Y'), Cr = 512 + 2.51 (R - Y'); luma cap
            c_cb <= to_signed(512, 12) + resize(shift_right(c_db, 3), 12);
            c_cr <= to_signed(512, 12) + resize(shift_right(c_dr, 3), 12) + resize(shift_right(c_dr, 5), 12);
            if c_y10 > 776 then c_yc <= to_unsigned(776, 10); else c_yc <= c_y10(9 downto 0); end if;
            -- 51: the hardware's convention (U carries Cr, V carries Cb); the Reef's blue rings
            if e_grf = '1' and f_in(50) = '1' then
                c_y51 <= to_unsigned(C_BLY, 10);
                c_u51 <= to_unsigned(C_CU_BLUE_U, 10);
                c_v51 <= to_unsigned(C_CU_BLUE_V, 10);
            else
                -- (Cb = 512 + (14 B - 5 R - 9 G) / 8 in [66, 958], Cr in [74, 950]: no clip needed)
                c_y51 <= c_yc;
                c_u51 <= unsigned(c_cr(9 downto 0));
                c_v51 <= unsigned(c_cb(9 downto 0));
            end if;
            -- 52: black outside the generated avid
            if av(51) = '0' then
                s_yF <= to_unsigned(64, 10); s_uF <= to_unsigned(512, 10); s_vF <= to_unsigned(512, 10);
            else
                s_yF <= c_y51; s_uF <= c_u51; s_vF <= c_v51;
            end if;
            s_bah <= s_bah(6 downto 0) & av(51);
        end if;
    end process p_col;

    ---------------------------------------------------------------------------
    -- [F] Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent 8-sums, resynced to 7 x neutral +
    -- the first active pixel), luma [1 2 1]/4 at the same centre, the blanking gate
    ---------------------------------------------------------------------------
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= cring(to_integer(s_dr));
            cring(to_integer(s_dp)) <= std_logic_vector(s_uF(9 downto 2)) & std_logic_vector(s_vF(9 downto 2));
            s_fa <= s_qa;
        end if;
    end process p_cring;

    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            yd(1) <= s_yF;
            for k in 2 to 5 loop yd(k) <= yd(k - 1); end loop;
            -- F+1: chroma sums; luma [1 2 1]
            if s_bah = "00000000" then
                s_bau <= to_unsigned(1024, 11); s_bav <= to_unsigned(1024, 11);
            else
                s_bau <= s_bau + s_uF(9 downto 2) - unsigned(s_fa(15 downto 8));
                s_bav <= s_bav + s_vF(9 downto 2) - unsigned(s_fa(7 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_s := resize(yd(5), 12) + shift_left(resize(yd(4), 12), 1) + resize(yd(3), 12);
            s_y1 <= v_s(11 downto 2);
            -- F+2: chroma out
            v_s := resize(s_bau, 12) + s_baud; s_u2 <= v_s(11 downto 2);
            v_s := resize(s_bav, 12) + s_bavd; s_v2 <= v_s(11 downto 2);
            s_y2 <= s_y1;
            -- F+3: (the luma's 13 / 16 is folded into the conversion)
            s_y3 <= s_y2; s_u3 <= s_u2; s_v3 <= s_v2;
            -- F+4: blanking gate, on the avid of the pixel the filters centre on
            if av(C_AVO - 1) = '1' then
                s_y4 <= s_y3; s_u4 <= s_u3; s_v4 <= s_v3;
            else
                s_y4 <= to_unsigned(64, 10); s_u4 <= to_unsigned(512, 10); s_v4 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y4);
    data_out.u       <= std_logic_vector(s_u4);
    data_out.v       <= std_logic_vector(s_v4);
    data_out.hsync_n <= sy_f(0);
    data_out.vsync_n <= sy_f(1);
    data_out.field_n <= sy_f(2);
    data_out.avid    <= av(C_AVO);

end architecture cuttle;
