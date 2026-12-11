-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Latent
-- Author:              czartroniks
--
-- A picture that is in no frame. Every frame is plain static; the camera
-- picture only decides how the static moves. Each pixel shows one fixed
-- pattern of static, read at its own position less an offset that belongs to
-- its class (a grey level or a hue of the picture). All pixels of a class
-- share one offset, so each class is a rigid sheet of static sliding behind
-- that part of the picture. Stop the motion and every sheet is the same
-- static again. (Random-dot kinematograms: Julesz; Braddick 1974.)
--
-- Engine:
--   picture  box of 4 pixels (2 at SD) on Y, U, V, then a one-pole average
--            down the screen: a soft quarter-width copy (r_pic)
--   class    grey -> level through a table refilled every field between the
--            field's darkest and brightest (r_lut), or hue -> one of 16
--            sectors x 4 strengths
--   blocks   a screen-fixed grid of dash-sized blocks, each row of blocks
--            starting at its own place. The class is taken once per block,
--            on the block row's first line, and held for its other lines
--            (r_hold), so a sheet's edge is as ragged as the static
--   sheets   class -> offset x, offset y, coherence (r_off). A sequencer in
--            vertical blanking moves every offset on by its own velocity:
--            one serial multiplier, sine and class tables in block RAM
--   static   dash position = pixel position x 1/size (two accumulators)
--            less the sheet offset, plus a start that differs for every row
--            of dashes; a three-table hash of the dash's column and row
--            gives the dot, the star bits and the "riding" draw
--   mix      camera x (1 - Vanish) + dot level; chroma on one shared
--            multiplier (U on even pixels, V on odd); [1 2 1] on luma
--
-- Latency: 36 clocks in every mode. processing_delay_clks = 36.
--
-- Register map:
--   registers_in(0)    K1 Grain    dash size, 2..24 pixels at 1080p
--   registers_in(1)    K2 Code     Depth / Compass / Hue / Streams
--   registers_in(2)    K3 Levels   2..16 sheets (Hue: 4 / 8 / 16 directions)
--   registers_in(3)    K4 Angle    direction of travel, full circle
--   registers_in(4)    K5 Speed    bipolar, still at centre
--   registers_in(5)    K6 Depth    how far the picture pulls the sheets apart
--   registers_in(6)(0) S7  Motion  Drift / Rock
--   registers_in(6)(1) S8  Dots    Static / Stars
--   registers_in(6)(2) S9  Colour  Blind / Tinted
--   registers_in(6)(3) S10 Way     Fore / Back
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Vanish  how much of the picture leaves the frame
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture latent of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 36;

    -- "cN" = a register that holds pixel k N clocks after data_in carried it.
    constant C_N_Y  : natural := 24;   -- luma + sync ring   c2 -> c28
    constant C_N_UV : natural := 27;   -- chroma ring        c2 -> c31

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

    -- a + b or a - b on one carry chain (sub = '1' subtracts)
    function f_addsub(a, b : signed; sub : std_logic) return signed is
        variable x, y, s : signed(a'length downto 0);
        variable bb      : signed(a'length - 1 downto 0);
    begin
        bb := b;
        if sub = '1' then
            bb := not bb;
        end if;
        x := a & '1';
        y := bb & sub;
        s := x + y;
        return s(a'length downto 1);
    end function;

    -- a held knob follows once it is 4 or more counts away
    function f_move(k, h : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(k, 11)) - signed(resize(h, 11));
        return not (d(10 downto 2) = "000000000" or d(10 downto 2) = "111111111");
    end function;

    function f_rot3(v : unsigned(7 downto 0)) return unsigned is
    begin
        return v(4 downto 0) & v(7 downto 5);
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

    ---------------------------------------------------------------------------
    -- Tables (made by .latent_work/gen_tables.py)
    --   C_T1, C_T2, C_T3  the hash: a permutation, state + riding draw,
    --                     dot + star level + star draw
    --   C_JIT             where each row of dashes starts
    --   C_SC              per-field scales, index = kind(4) & grain(5):
    --                     0..2 dashes per pixel (1080 / 720 / SD),
    --                     3..9 dash rows per line, 10..14 speed scale by
    --                     field rate, 15 rock rate by field rate
    --   C_R8              0..255 sine; 256.. class value, row = levels - 2
    --                     (row 15: the four hue strengths)
    ---------------------------------------------------------------------------
    type t_rom8   is array (0 to 255) of std_logic_vector(7 downto 0);
    type t_rom16  is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_rom8w  is array (0 to 511) of std_logic_vector(7 downto 0);
    type t_rom16w is array (0 to 511) of std_logic_vector(15 downto 0);

    constant C_T1 : t_rom8 := (
        x"0F", x"44", x"FF", x"00", x"5C", x"C9", x"1C", x"74", x"6A", x"22", x"45", x"0C", x"3A", x"1B", x"6E", x"E6",
        x"05", x"6B", x"02", x"6C", x"07", x"AB", x"70", x"A5", x"DB", x"25", x"3F", x"4F", x"12", x"59", x"4B", x"A9",
        x"D1", x"DE", x"F7", x"0B", x"1A", x"ED", x"F4", x"96", x"9C", x"C2", x"08", x"DC", x"C0", x"CF", x"A4", x"C6",
        x"04", x"48", x"77", x"2D", x"FD", x"85", x"A2", x"65", x"A8", x"7D", x"8D", x"D2", x"FC", x"91", x"DD", x"8B",
        x"2C", x"60", x"E4", x"4A", x"81", x"5E", x"7E", x"73", x"35", x"10", x"B5", x"03", x"1D", x"50", x"C3", x"34",
        x"B3", x"14", x"E9", x"66", x"CB", x"CE", x"2F", x"AE", x"88", x"36", x"52", x"3E", x"E2", x"5B", x"F2", x"EB",
        x"29", x"D3", x"F1", x"FE", x"3C", x"C7", x"57", x"F8", x"CD", x"75", x"55", x"43", x"C8", x"DA", x"15", x"A1",
        x"82", x"58", x"31", x"71", x"97", x"09", x"92", x"32", x"1E", x"41", x"CC", x"E7", x"21", x"87", x"6F", x"EE",
        x"9D", x"7F", x"06", x"E3", x"94", x"23", x"2B", x"8F", x"30", x"D7", x"0D", x"78", x"38", x"20", x"B1", x"DF",
        x"19", x"16", x"5A", x"BA", x"D9", x"83", x"D0", x"9E", x"8C", x"FB", x"49", x"42", x"98", x"A6", x"A3", x"BF",
        x"F6", x"2E", x"9B", x"47", x"B6", x"0E", x"13", x"64", x"86", x"3B", x"76", x"37", x"7B", x"AF", x"93", x"B7",
        x"BB", x"4E", x"B8", x"24", x"51", x"F0", x"54", x"5F", x"69", x"E1", x"F5", x"6D", x"D4", x"9A", x"A0", x"BC",
        x"18", x"E8", x"EF", x"2A", x"99", x"BE", x"CA", x"90", x"7A", x"62", x"AC", x"8A", x"28", x"40", x"56", x"B4",
        x"C1", x"AD", x"84", x"B2", x"D8", x"67", x"E5", x"EA", x"7C", x"D6", x"63", x"26", x"53", x"68", x"F3", x"8E",
        x"E0", x"3D", x"72", x"B9", x"C4", x"46", x"01", x"79", x"61", x"4D", x"17", x"AA", x"D5", x"0A", x"5D", x"FA",
        x"B0", x"F9", x"1F", x"4C", x"11", x"BD", x"33", x"A7", x"EC", x"95", x"9F", x"89", x"80", x"39", x"C5", x"27");
    constant C_T2 : t_rom16 := (
        x"06FE", x"258E", x"2EB4", x"2DC1", x"29DA", x"235E", x"2E05", x"00FA", x"1BDC", x"39CE", x"16D9", x"0365", x"21B3", x"0E83", x"0D1A", x"1982",
        x"1ACF", x"0035", x"2FF6", x"14EC", x"1FD7", x"2ECB", x"099B", x"0A25", x"00E5", x"1D4D", x"1933", x"2916", x"076D", x"0C74", x"1B40", x"3F3E",
        x"1D1B", x"0C72", x"1393", x"262B", x"1023", x"0856", x"393A", x"2106", x"348A", x"3EA0", x"2866", x"3B3C", x"06C2", x"2839", x"190D", x"1803",
        x"2CDD", x"3212", x"192C", x"0062", x"1D60", x"224F", x"3BC4", x"0159", x"3038", x"24A2", x"3908", x"253B", x"0BCA", x"01F4", x"360C", x"3CBC",
        x"1FBE", x"0F00", x"2864", x"0FA6", x"297F", x"3D55", x"3EFC", x"398C", x"1D11", x"15ED", x"17D8", x"3A46", x"3380", x"3A1D", x"1390", x"18E0",
        x"127B", x"0E4E", x"32AD", x"17AF", x"2F69", x"3510", x"3B9D", x"3577", x"042E", x"2B20", x"11A5", x"3541", x"329E", x"01AB", x"247A", x"22C7",
        x"3745", x"0DC0", x"3618", x"0ACC", x"3178", x"0343", x"31C8", x"1C68", x"0453", x"08B9", x"3CBF", x"2534", x"3889", x"1EA3", x"3631", x"15FD",
        x"1EAC", x"0970", x"1B6F", x"3E50", x"20B0", x"02EE", x"3FBD", x"0EB8", x"1CE3", x"0715", x"1A5F", x"3C88", x"241C", x"2DD4", x"16F9", x"34D5",
        x"04DE", x"3F0B", x"3A2A", x"1476", x"0C02", x"1C1E", x"34F7", x"3614", x"127D", x"2E58", x"05F2", x"1A61", x"053D", x"2F97", x"10D1", x"174A",
        x"0285", x"207E", x"135B", x"066B", x"38AA", x"3163", x"028B", x"25A1", x"0E37", x"170A", x"0FD2", x"2C5C", x"1EA8", x"2AFB", x"3786", x"30EA",
        x"225A", x"2C67", x"26E1", x"3026", x"2379", x"35F3", x"1248", x"2228", x"10A7", x"2B30", x"1399", x"2651", x"382F", x"1896", x"2A92", x"2D21",
        x"1B6A", x"2709", x"2057", x"235D", x"1F54", x"0D0E", x"0895", x"3C27", x"09E4", x"15B7", x"2404", x"05A9", x"2D2D", x"1181", x"316E", x"2C1F",
        x"0687", x"3DC6", x"34B5", x"1573", x"0AF5", x"274C", x"1EE2", x"03AE", x"0413", x"3B32", x"3719", x"3D94", x"098F", x"30C3", x"0B98", x"334B",
        x"1452", x"20D0", x"106C", x"0B22", x"2A49", x"29C9", x"27BB", x"0F42", x"2BCD", x"3229", x"3F71", x"1FB6", x"07F1", x"0CF0", x"21E7", x"11D3",
        x"1C8D", x"3344", x"33EF", x"27C5", x"11DF", x"2AA4", x"2B91", x"3736", x"21BA", x"169C", x"05B1", x"269A", x"1AFF", x"0324", x"0275", x"0B0F",
        x"389F", x"18D6", x"0AE8", x"0D3F", x"23E9", x"3D7C", x"1217", x"1401", x"2884", x"3EF8", x"2F07", x"08DB", x"16E6", x"01B2", x"0747", x"3AEB");
    constant C_T3 : t_rom16 := (
        x"286B", x"BAB9", x"044F", x"D549", x"558C", x"1FF8", x"FE64", x"F7AA", x"B819", x"C2FF", x"6E21", x"7E46", x"F095", x"58CF", x"928C", x"79C2",
        x"5275", x"8738", x"9CA6", x"ADA7", x"3BD5", x"5962", x"F4DB", x"DD4D", x"A266", x"6A73", x"AA35", x"862B", x"B510", x"1B43", x"894B", x"8B64",
        x"D28F", x"9332", x"12EE", x"EE5E", x"995F", x"80B8", x"3174", x"0D1C", x"F987", x"C965", x"62F6", x"6F4C", x"D6CF", x"14BD", x"E399", x"0FD9",
        x"8A0A", x"D061", x"B3A8", x"EB34", x"77E8", x"8321", x"ED9D", x"A9B1", x"8D03", x"C038", x"43B3", x"4131", x"CFB7", x"BBFA", x"B49B", x"A151",
        x"0111", x"5E93", x"CCE1", x"2422", x"7106", x"42CA", x"1CE5", x"4785", x"73D8", x"907E", x"7B6A", x"EC14", x"B2D0", x"65EC", x"00E0", x"1A79",
        x"0B32", x"079F", x"0213", x"3F86", x"697F", x"2D0F", x"3393", x"7C0E", x"DE57", x"3892", x"BD67", x"4DA2", x"E4B7", x"761A", x"3E55", x"E634",
        x"2FC7", x"2E99", x"5CE0", x"1532", x"C8F6", x"9E76", x"8431", x"B779", x"089D", x"6103", x"9105", x"AE24", x"2798", x"8258", x"9A2C", x"EACC",
        x"0306", x"A497", x"236F", x"FF4F", x"E99A", x"9429", x"C690", x"4418", x"8F23", x"3493", x"0948", x"4BE8", x"CED8", x"19E1", x"B030", x"CD3F",
        x"746B", x"53EC", x"F2B3", x"51C4", x"C382", x"F526", x"9D4E", x"851A", x"1674", x"D472", x"CA24", x"C4BF", x"46B5", x"BF4C", x"AC58", x"4C77",
        x"2AF5", x"6BAB", x"E7EE", x"68F9", x"78FD", x"7D2A", x"DB74", x"B163", x"5679", x"E8B5", x"4AB5", x"888F", x"8C6D", x"F18A", x"CB27", x"72A7",
        x"A5F3", x"F3E8", x"4595", x"DF4D", x"3201", x"C569", x"407B", x"571D", x"3A7F", x"13C5", x"95D9", x"81B0", x"2972", x"50A2", x"1EED", x"0E34",
        x"376C", x"20D4", x"2B14", x"1883", x"C761", x"4E8A", x"63A1", x"A820", x"3544", x"212E", x"BEB9", x"F89C", x"A00E", x"665A", x"7FA3", x"D31C",
        x"D965", x"F64F", x"70A1", x"67A6", x"BC85", x"5D28", x"1793", x"98B2", x"EF9B", x"D7EB", x"DA02", x"3CD9", x"1014", x"5B75", x"AF7A", x"5A98",
        x"E0C4", x"FA35", x"FB98", x"E5D3", x"0547", x"B94A", x"6D44", x"DC9A", x"9BB4", x"A648", x"6CC2", x"258C", x"9750", x"B61B", x"E1CA", x"497B",
        x"222D", x"C147", x"0A83", x"3077", x"6078", x"2CEE", x"11FB", x"54F4", x"39E5", x"4F8A", x"7ABC", x"4813", x"D8B1", x"ABB8", x"36BB", x"8ECE",
        x"FD2F", x"5FD0", x"E2B8", x"6400", x"75D1", x"FC68", x"9F59", x"2604", x"1D1C", x"0670", x"A7CA", x"0CCD", x"A3C7", x"D10A", x"96B4", x"3D92");
    constant C_JIT : t_rom8 := (
        x"A5", x"2E", x"4F", x"7D", x"E6", x"62", x"6D", x"F3", x"AE", x"F8", x"40", x"BB", x"34", x"7E", x"37", x"83",
        x"DF", x"8A", x"71", x"2A", x"B9", x"93", x"C1", x"3C", x"20", x"48", x"B6", x"EC", x"6E", x"F8", x"55", x"D6",
        x"22", x"5C", x"42", x"F7", x"9F", x"37", x"A1", x"B1", x"61", x"4B", x"5E", x"E1", x"10", x"15", x"CE", x"D6",
        x"32", x"09", x"D3", x"6A", x"F5", x"57", x"EC", x"C7", x"6E", x"94", x"A4", x"2B", x"D5", x"6F", x"13", x"03",
        x"90", x"40", x"F4", x"7D", x"91", x"39", x"43", x"AD", x"6D", x"84", x"54", x"81", x"44", x"32", x"7E", x"BB",
        x"55", x"65", x"07", x"57", x"29", x"98", x"3A", x"4E", x"07", x"ED", x"27", x"83", x"78", x"23", x"A8", x"85",
        x"87", x"98", x"79", x"C8", x"84", x"5C", x"B9", x"7D", x"28", x"E2", x"86", x"0C", x"17", x"0E", x"49", x"88",
        x"47", x"FD", x"3A", x"BA", x"AC", x"A0", x"7E", x"CE", x"30", x"43", x"70", x"E2", x"D5", x"4B", x"92", x"8E",
        x"AD", x"64", x"B8", x"BA", x"18", x"DB", x"44", x"B5", x"1E", x"A5", x"00", x"F9", x"46", x"50", x"31", x"95",
        x"D1", x"25", x"04", x"E9", x"79", x"00", x"06", x"A7", x"47", x"A9", x"26", x"28", x"DA", x"BE", x"AD", x"AB",
        x"21", x"80", x"AA", x"A0", x"B5", x"F1", x"F6", x"45", x"73", x"73", x"60", x"42", x"45", x"B8", x"76", x"A8",
        x"79", x"48", x"F7", x"DE", x"C2", x"25", x"AC", x"4E", x"8D", x"06", x"47", x"F0", x"53", x"EC", x"83", x"00",
        x"30", x"A9", x"96", x"DB", x"88", x"91", x"35", x"1A", x"2F", x"6E", x"4C", x"5A", x"4F", x"62", x"36", x"32",
        x"38", x"7A", x"64", x"14", x"FF", x"88", x"6F", x"2F", x"1E", x"FE", x"0D", x"78", x"31", x"07", x"5D", x"FA",
        x"73", x"1A", x"4D", x"D4", x"F1", x"E9", x"07", x"4B", x"42", x"F0", x"EE", x"63", x"76", x"D2", x"7E", x"7B",
        x"41", x"FE", x"B1", x"22", x"D0", x"F7", x"E9", x"B2", x"9A", x"6C", x"F6", x"11", x"06", x"D8", x"78", x"00");
    constant C_SC : t_rom16w := (
        x"8000", x"7624", x"6D0A", x"64A4", x"5CE3", x"55BC", x"4F21", x"4909", x"4368", x"3E37", x"396C", x"3500", x"30EB", x"2D26", x"29AC", x"2676",
        x"2380", x"20C4", x"1E3E", x"1BE9", x"19C3", x"17C7", x"15F2", x"1441", x"12B2", x"1141", x"0FED", x"0EB3", x"0D91", x"0C85", x"0B8F", x"0AAB",
        x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"76B2", x"6D8D", x"651D", x"5D53", x"5622", x"4F80", x"4960", x"43B9", x"3E82", x"39B1",
        x"3540", x"3125", x"2D5C", x"29DE", x"26A4", x"23AA", x"20EB", x"1E62", x"1C0B", x"19E2", x"17E3", x"160C", x"145A", x"12C8", x"1156", x"1000",
        x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"8000", x"7C6E", x"72D9", x"6A00", x"61D6", x"5A4C", x"5358", x"4CEC",
        x"46FF", x"4187", x"3C7B", x"37D2", x"3386", x"2F8E", x"2BE4", x"2882", x"2564", x"2282", x"1FDA", x"1D66", x"1B22", x"190B", x"171D", x"1555",
        x"FFFF", x"EC48", x"DA14", x"C948", x"B9C7", x"AB77", x"9E42", x"9211", x"86D1", x"7C6E", x"72D9", x"6A00", x"61D6", x"5A4C", x"5358", x"4CEC",
        x"46FF", x"4187", x"3C7B", x"37D2", x"3386", x"2F8E", x"2BE4", x"2882", x"2564", x"2282", x"1FDA", x"1D66", x"1B22", x"190B", x"171D", x"1555",
        x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"ED63", x"DB1A", x"CA39", x"BAA6", x"AC45", x"9F00", x"92C0", x"8773", x"7D04", x"7362",
        x"6A7F", x"624B", x"5AB9", x"53BC", x"4D49", x"4755", x"41D6", x"3CC4", x"3815", x"33C3", x"2FC7", x"2C19", x"28B3", x"2590", x"22AC", x"2000",
        x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"F8DD", x"E5B1", x"D400", x"C3AB", x"B499", x"A6AF", x"99D9",
        x"8DFF", x"830F", x"78F6", x"6FA5", x"670B", x"5F1B", x"57C8", x"5105", x"4AC7", x"4505", x"3FB4", x"3ACB", x"3644", x"3216", x"2E3A", x"2AAB",
        x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"EE80", x"DC21", x"CB2C", x"BB85", x"AD14",
        x"9FBF", x"9370", x"8815", x"7D9A", x"73ED", x"6AFF", x"62C1", x"5B25", x"5420", x"4DA5", x"47AA", x"4225", x"3D0D", x"3859", x"3402", x"3000",
        x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FCC8", x"E94F", x"D756", x"C6C0", x"B771", x"A94F", x"9C45", x"903B",
        x"851F", x"7ADE", x"7167", x"68AB", x"609B", x"592A", x"524B", x"4BF5", x"461B", x"40B4", x"3BB8", x"371F", x"32E0", x"2EF5", x"2B57", x"2800",
        x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF",
        x"FFFF", x"FFFF", x"FFFF", x"FB33", x"E7DA", x"D5FE", x"C582", x"B64B", x"A840", x"9B4A", x"8F54", x"844A", x"7A19", x"70B1", x"6803", x"6000",
        x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF",
        x"FFFF", x"F5BB", x"E2CE", x"D155", x"C135", x"B253", x"A497", x"97E9", x"8C36", x"8169", x"7771", x"6E3D", x"65C0", x"5DE9", x"56AD", x"5000",
        x"0215", x"01EC", x"01C6", x"01A3", x"0183", x"0165", x"0149", x"0130", x"0119", x"0103", x"00EF", x"00DD", x"00CC", x"00BC", x"00AD", x"00A0",
        x"0094", x"0088", x"007E", x"0074", x"006B", x"0063", x"005B", x"0054", x"004E", x"0048", x"0042", x"003D", x"0038", x"0034", x"0030", x"002C",
        x"027F", x"024E", x"0221", x"01F7", x"01D0", x"01AC", x"018B", x"016D", x"0151", x"0137", x"011F", x"0109", x"00F4", x"00E2", x"00D0", x"00C0",
        x"00B1", x"00A4", x"0097", x"008B", x"0081", x"0077", x"006E", x"0065", x"005D", x"0056", x"0050", x"0049", x"0044", x"003F", x"003A", x"0035",
        x"042A", x"03D8", x"038C", x"0346", x"0305", x"02CA", x"0293", x"0260", x"0231", x"0206", x"01DE", x"01B9", x"0197", x"0178", x"015B", x"0140",
        x"0128", x"0111", x"00FC", x"00E8", x"00D6", x"00C6", x"00B7", x"00A9", x"009C", x"0090", x"0085", x"007A", x"0071", x"0068", x"0060", x"0059",
        x"04FF", x"049C", x"0441", x"03ED", x"03A0", x"0358", x"0317", x"02DA", x"02A1", x"026E", x"023E", x"0211", x"01E9", x"01C3", x"01A0", x"0180",
        x"0163", x"0147", x"012E", x"0117", x"0101", x"00EE", x"00DB", x"00CA", x"00BB", x"00AC", x"009F", x"0093", x"0088", x"007D", x"0073", x"006B",
        x"0534", x"04CD", x"046F", x"0417", x"03C7", x"037C", x"0337", x"02F8", x"02BD", x"0287", x"0256", x"0228", x"01FD", x"01D6", x"01B2", x"0190",
        x"0171", x"0155", x"013B", x"0122", x"010C", x"00F7", x"00E4", x"00D3", x"00C3", x"00B4", x"00A6", x"0099", x"008D", x"0082", x"0078", x"006F",
        x"006B", x"0080", x"00D5", x"0100", x"010A", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000");
    constant C_R8 : t_rom8w := (
        x"00", x"03", x"06", x"09", x"0C", x"10", x"13", x"16", x"19", x"1C", x"1F", x"22", x"25", x"28", x"2B", x"2E",
        x"31", x"33", x"36", x"39", x"3C", x"3F", x"41", x"44", x"47", x"49", x"4C", x"4E", x"51", x"53", x"55", x"58",
        x"5A", x"5C", x"5E", x"60", x"62", x"64", x"66", x"68", x"6A", x"6B", x"6D", x"6F", x"70", x"71", x"73", x"74",
        x"75", x"76", x"78", x"79", x"7A", x"7A", x"7B", x"7C", x"7D", x"7D", x"7E", x"7E", x"7E", x"7F", x"7F", x"7F",
        x"7F", x"7F", x"7F", x"7F", x"7E", x"7E", x"7E", x"7D", x"7D", x"7C", x"7B", x"7A", x"7A", x"79", x"78", x"76",
        x"75", x"74", x"73", x"71", x"70", x"6F", x"6D", x"6B", x"6A", x"68", x"66", x"64", x"62", x"60", x"5E", x"5C",
        x"5A", x"58", x"55", x"53", x"51", x"4E", x"4C", x"49", x"47", x"44", x"41", x"3F", x"3C", x"39", x"36", x"33",
        x"31", x"2E", x"2B", x"28", x"25", x"22", x"1F", x"1C", x"19", x"16", x"13", x"10", x"0C", x"09", x"06", x"03",
        x"00", x"FD", x"FA", x"F7", x"F4", x"F0", x"ED", x"EA", x"E7", x"E4", x"E1", x"DE", x"DB", x"D8", x"D5", x"D2",
        x"CF", x"CD", x"CA", x"C7", x"C4", x"C1", x"BF", x"BC", x"B9", x"B7", x"B4", x"B2", x"AF", x"AD", x"AB", x"A8",
        x"A6", x"A4", x"A2", x"A0", x"9E", x"9C", x"9A", x"98", x"96", x"95", x"93", x"91", x"90", x"8F", x"8D", x"8C",
        x"8B", x"8A", x"88", x"87", x"86", x"86", x"85", x"84", x"83", x"83", x"82", x"82", x"82", x"81", x"81", x"81",
        x"81", x"81", x"81", x"81", x"82", x"82", x"82", x"83", x"83", x"84", x"85", x"86", x"86", x"87", x"88", x"8A",
        x"8B", x"8C", x"8D", x"8F", x"90", x"91", x"93", x"95", x"96", x"98", x"9A", x"9C", x"9E", x"A0", x"A2", x"A4",
        x"A6", x"A8", x"AB", x"AD", x"AF", x"B2", x"B4", x"B7", x"B9", x"BC", x"BF", x"C1", x"C4", x"C7", x"CA", x"CD",
        x"CF", x"D2", x"D5", x"D8", x"DB", x"DE", x"E1", x"E4", x"E7", x"EA", x"ED", x"F0", x"F4", x"F7", x"FA", x"FD",
        x"81", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"00", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"D6", x"2A", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"C0", x"00", x"40", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"B4", x"E7", x"19", x"4C", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"AB", x"D6", x"00", x"2A", x"55", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"A5", x"CA", x"EE", x"12", x"36", x"5B", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"A1", x"C0", x"E0", x"00", x"20", x"40", x"5F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"9D", x"B9", x"D6", x"F2", x"0E", x"2A", x"47", x"63", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"9A", x"B4", x"CD", x"E7", x"00", x"19", x"33", x"4C", x"66", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"98", x"AF", x"C6", x"DD", x"F4", x"0C", x"23", x"3A", x"51", x"68", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"81", x"96", x"AB", x"C0", x"D6", x"EB", x"00", x"15", x"2A", x"40", x"55", x"6A", x"7F", x"7F", x"7F", x"7F",
        x"81", x"95", x"A8", x"BC", x"CF", x"E3", x"F6", x"0A", x"1D", x"31", x"44", x"58", x"6B", x"7F", x"7F", x"7F",
        x"81", x"93", x"A5", x"B7", x"CA", x"DC", x"EE", x"00", x"12", x"24", x"36", x"49", x"5B", x"6D", x"7F", x"7F",
        x"81", x"92", x"A3", x"B4", x"C5", x"D6", x"E7", x"F8", x"08", x"19", x"2A", x"3B", x"4C", x"5D", x"6E", x"7F",
        x"00", x"2A", x"55", x"7F", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00");
    constant C_F1 : t_rom8 := (
        x"90", x"5C", x"81", x"6D", x"30", x"E8", x"57", x"42", x"F6", x"DF", x"2E", x"F8", x"E5", x"D5", x"35", x"A5",
        x"3B", x"62", x"CC", x"32", x"D8", x"B2", x"3F", x"9B", x"67", x"54", x"7F", x"83", x"F1", x"7D", x"C6", x"77",
        x"37", x"50", x"76", x"56", x"A3", x"DE", x"43", x"AA", x"E4", x"22", x"D1", x"FA", x"12", x"38", x"BC", x"A7",
        x"6C", x"5A", x"CF", x"84", x"26", x"18", x"F0", x"07", x"9A", x"06", x"91", x"F7", x"B5", x"7E", x"B0", x"C2",
        x"E7", x"2D", x"61", x"B8", x"00", x"05", x"9C", x"B9", x"EE", x"1B", x"FC", x"4D", x"23", x"09", x"19", x"85",
        x"74", x"8A", x"3D", x"F2", x"1C", x"7A", x"1D", x"0B", x"CE", x"C1", x"AD", x"8C", x"34", x"0E", x"71", x"ED",
        x"17", x"DB", x"98", x"96", x"79", x"89", x"16", x"80", x"BD", x"75", x"60", x"FB", x"3E", x"FD", x"F3", x"A0",
        x"4B", x"BA", x"47", x"15", x"52", x"1A", x"7C", x"70", x"59", x"0A", x"F4", x"58", x"BF", x"65", x"8D", x"E6",
        x"11", x"AF", x"D6", x"FE", x"A6", x"B7", x"29", x"6B", x"B6", x"A1", x"9D", x"01", x"39", x"B3", x"08", x"C7",
        x"41", x"9F", x"8E", x"D7", x"20", x"D4", x"48", x"03", x"66", x"E9", x"8F", x"2A", x"AB", x"46", x"2F", x"A4",
        x"DA", x"99", x"88", x"CA", x"10", x"C4", x"53", x"EA", x"C0", x"8B", x"27", x"5B", x"D2", x"D0", x"DD", x"72",
        x"4C", x"97", x"6E", x"95", x"4E", x"44", x"13", x"94", x"B4", x"1E", x"EB", x"0D", x"33", x"36", x"3A", x"AC",
        x"55", x"C9", x"BB", x"25", x"31", x"3C", x"4A", x"28", x"C8", x"C5", x"4F", x"EF", x"6F", x"A9", x"45", x"51",
        x"92", x"E3", x"40", x"49", x"9E", x"68", x"F5", x"5D", x"D9", x"CD", x"73", x"64", x"1F", x"E1", x"D3", x"C3",
        x"21", x"69", x"6A", x"DC", x"93", x"2B", x"04", x"B1", x"02", x"E0", x"5E", x"2C", x"78", x"BE", x"CB", x"7B",
        x"0C", x"14", x"5F", x"AE", x"24", x"A8", x"E2", x"82", x"86", x"EC", x"63", x"FF", x"0F", x"F9", x"A2", x"87");
    constant C_F2 : t_rom8 := (
        x"C4", x"06", x"E2", x"84", x"A8", x"77", x"9E", x"E1", x"69", x"C0", x"9D", x"71", x"01", x"21", x"93", x"4F",
        x"B2", x"CB", x"64", x"F9", x"6F", x"44", x"4D", x"F2", x"57", x"29", x"C8", x"96", x"03", x"EF", x"46", x"40",
        x"3D", x"F8", x"B1", x"BA", x"A1", x"CD", x"78", x"37", x"CA", x"B3", x"C7", x"05", x"AB", x"97", x"16", x"38",
        x"DE", x"55", x"C3", x"AC", x"54", x"17", x"EC", x"D2", x"BC", x"A3", x"3B", x"D4", x"FF", x"AF", x"7C", x"8C",
        x"C5", x"72", x"F3", x"13", x"2A", x"81", x"22", x"5A", x"B6", x"3A", x"EE", x"CC", x"9B", x"63", x"86", x"6B",
        x"1B", x"0E", x"E6", x"61", x"3C", x"1E", x"6D", x"6C", x"8A", x"50", x"43", x"7E", x"10", x"28", x"ED", x"5C",
        x"66", x"30", x"A0", x"1C", x"DB", x"0C", x"D3", x"D5", x"35", x"EB", x"F4", x"07", x"D1", x"E4", x"F6", x"20",
        x"1D", x"19", x"B7", x"1A", x"D9", x"FD", x"53", x"08", x"2F", x"C1", x"B8", x"5D", x"7F", x"33", x"C9", x"7A",
        x"5B", x"E9", x"8D", x"39", x"68", x"80", x"34", x"E7", x"D8", x"42", x"FB", x"60", x"A9", x"C2", x"32", x"4E",
        x"12", x"00", x"58", x"99", x"C6", x"74", x"18", x"7D", x"95", x"6A", x"87", x"FE", x"25", x"A5", x"F1", x"49",
        x"EA", x"BF", x"92", x"F7", x"91", x"B9", x"4A", x"90", x"4B", x"B4", x"26", x"B5", x"4C", x"0F", x"27", x"6E",
        x"5F", x"8B", x"82", x"AE", x"24", x"FA", x"70", x"73", x"E0", x"BB", x"11", x"E8", x"89", x"59", x"47", x"45",
        x"CF", x"DF", x"04", x"B0", x"09", x"52", x"0A", x"56", x"DD", x"DC", x"8F", x"7B", x"9F", x"A4", x"88", x"AA",
        x"A6", x"2D", x"F0", x"41", x"D7", x"2C", x"14", x"3F", x"BD", x"5E", x"85", x"65", x"02", x"51", x"3E", x"0B",
        x"A2", x"D6", x"94", x"1F", x"D0", x"75", x"36", x"15", x"79", x"E5", x"BE", x"9C", x"A7", x"23", x"AD", x"2B",
        x"83", x"48", x"F5", x"9A", x"67", x"31", x"2E", x"0D", x"E3", x"CE", x"DA", x"98", x"8E", x"FC", x"76", x"62");
    constant C_F3 : t_rom16 := (
        x"02DF", x"E9FD", x"5D60", x"01DD", x"A9FB", x"594C", x"6E63", x"2AB8", x"B62D", x"974E", x"0B8A", x"5395", x"1414", x"9FD7", x"C101", x"EE5C",
        x"5266", x"E469", x"76CA", x"91C7", x"6B20", x"F965", x"F88B", x"F205", x"5409", x"8F74", x"8513", x"92D0", x"CAAA", x"CCAC", x"D8A9", x"1F1D",
        x"379E", x"74AB", x"FA82", x"9BF6", x"2B44", x"C0F5", x"BD69", x"D652", x"9DB5", x"1A10", x"3B1F", x"718D", x"CEFE", x"7368", x"2041", x"2354",
        x"6080", x"16C2", x"AB83", x"9A1B", x"B145", x"8496", x"833B", x"6D6D", x"6C19", x"48AD", x"3E76", x"22AB", x"6A46", x"FEB8", x"A525", x"0DD3",
        x"5E84", x"72F9", x"CBD9", x"1EC6", x"DEFD", x"DA16", x"125F", x"38C7", x"7F4A", x"D2D8", x"E579", x"F7F2", x"0633", x"1D20", x"D083", x"F627",
        x"A6C9", x"9570", x"1BA3", x"563D", x"1CE5", x"1853", x"FB41", x"5C78", x"6360", x"30EE", x"4E7C", x"3670", x"775E", x"B8FA", x"EC46", x"7910",
        x"EBEF", x"C774", x"17A2", x"A35B", x"7860", x"DBA8", x"C365", x"0956", x"7B2A", x"B247", x"E842", x"197A", x"8EA1", x"AF57", x"6216", x"4A29",
        x"E091", x"009E", x"50BC", x"440D", x"4D87", x"ACD9", x"C9B5", x"DD6A", x"2FFF", x"BF36", x"43D2", x"315A", x"1320", x"C445", x"4274", x"B3B9",
        x"2E13", x"DF84", x"5B57", x"7A4F", x"8B1E", x"B534", x"34E3", x"BA8F", x"CD24", x"9CE5", x"3A13", x"751E", x"F3F4", x"AA04", x"8799", x"B0DB",
        x"8DF0", x"BEE8", x"C503", x"7C88", x"5837", x"57F9", x"B7B3", x"F1C1", x"0E7D", x"F00D", x"0581", x"E103", x"7EEA", x"DCC9", x"9687", x"4156",
        x"A85C", x"4799", x"40D3", x"AD5F", x"7D3D", x"327C", x"7019", x"1545", x"9E6E", x"28B7", x"49C9", x"A009", x"807E", x"EFED", x"6874", x"5A66",
        x"A464", x"61BF", x"4FFC", x"357A", x"C686", x"A748", x"101F", x"BB56", x"FD63", x"39A8", x"CF02", x"8694", x"A126", x"0A82", x"A2C6", x"8149",
        x"466B", x"B42A", x"D12E", x"3F0A", x"2701", x"98E6", x"F584", x"2CF3", x"6758", x"D95D", x"6FDD", x"FF5B", x"08AF", x"E3D7", x"82A7", x"115A",
        x"0C72", x"992A", x"0789", x"88D5", x"552E", x"D5BE", x"038E", x"3372", x"D39D", x"E283", x"C277", x"FC36", x"F4C0", x"E657", x"BC35", x"690F",
        x"931F", x"E7C7", x"5F64", x"4BE8", x"89F3", x"6536", x"D414", x"8A80", x"9471", x"3D44", x"C836", x"2DDB", x"6616", x"04BC", x"EA45", x"6445",
        x"26C0", x"5117", x"2998", x"D7FE", x"21EA", x"B93A", x"4C7A", x"0F28", x"453D", x"EDBC", x"241A", x"8CB9", x"2597", x"9050", x"3C54", x"AE82");

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_pic  is array (0 to 511) of std_logic_vector(23 downto 0);
    type t_hold is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_lut  is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_off  is array (0 to 63) of std_logic_vector(47 downto 0);
    type t_ry   is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_ruv  is array (0 to 255) of std_logic_vector(31 downto 0);

    signal r_pic  : t_pic  := (others => (others => '0'));   -- soft quarter-width picture, V & U & Y
    signal r_hold : t_hold := (others => (others => '0'));   -- class of each block of the current block row
    signal r_lut  : t_lut  := (others => (others => '0'));   -- grey -> level
    signal r_off  : t_off  := (others => (others => '0'));   -- class -> coherence & offset y & offset x
    signal r_ry   : t_ry   := (others => (others => '0'));   -- luma + syncs alignment
    signal r_ruv  : t_ruv  := (others => (others => '0'));   -- chroma alignment

    signal s_pq   : std_logic_vector(23 downto 0) := (others => '0');
    signal s_pqr  : std_logic_vector(23 downto 0) := (others => '0');
    signal s_hq   : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_lq   : std_logic_vector(15 downto 0) := (others => '0');
    signal s_oq   : std_logic_vector(47 downto 0) := (others => '0');
    signal s_or   : std_logic_vector(47 downto 0) := (others => '0');
    signal s_ry_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_ruv_q : std_logic_vector(31 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_pic  : signal is true;
    attribute no_rw_check of r_hold : signal is true;
    attribute no_rw_check of r_lut  : signal is true;
    attribute no_rw_check of r_off  : signal is true;
    attribute no_rw_check of r_ry   : signal is true;
    attribute no_rw_check of r_ruv  : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_sd      : std_logic := '0';
    signal s_varx    : unsigned(3 downto 0) := (others => '0');
    signal s_vary    : unsigned(3 downto 0) := (others => '0');
    signal s_varw    : unsigned(3 downto 0) := (others => '0');
    signal s_rate    : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_x : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn : std_logic := '0';
    signal s2_y, s2_u, s2_v : unsigned(9 downto 0) := (others => '0');
    signal s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(35 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');

    -- box, soft picture
    signal s_q     : unsigned(1 downto 0) := (others => '0');
    signal s_acy, s_acu, s_acv : unsigned(9 downto 0) := (others => '0');
    signal s_bx_y, s_bx_u, s_bx_v : unsigned(7 downto 0) := (others => '0');
    signal s_bdump : std_logic := '0';
    signal s_pra, s_pwa : unsigned(8 downto 0) := (others => '0');
    signal s_pwe   : std_logic := '0';
    signal s_sm_y, s_sm_u, s_sm_v : unsigned(7 downto 0) := (others => '0');
    signal s_smv   : std_logic := '0';
    signal s_mn_m, s_mx_m : unsigned(7 downto 0) := (others => '0');

    -- class
    signal s_lqr, s_lq7 : unsigned(3 downto 0) := (others => '0');
    signal s_su, s_sv, s_su6, s_sv6, s_swp : std_logic := '0';
    signal s_au, s_avm, s_mx, s_mn : unsigned(6 downto 0) := (others => '0');
    signal s_hs   : unsigned(3 downto 0) := (others => '0');
    signal s_hm   : unsigned(1 downto 0) := (others => '0');
    signal s_cq   : unsigned(5 downto 0) := (others => '0');

    -- block grid
    signal s_ub   : unsigned(25 downto 0) := (others => '0');
    signal s_bs   : std_logic := '0';
    signal s_cb   : unsigned(5 downto 0) := (others => '0');
    signal s_bx15 : unsigned(9 downto 0) := (others => '0');
    signal s_hwe  : std_logic := '0';
    signal s_cp   : unsigned(5 downto 0) := (others => '0');
    signal s_oa   : unsigned(5 downto 0);

    -- static
    signal s_v    : unsigned(23 downto 0) := (others => '0');
    signal s_fr   : std_logic := '0';
    signal s_jb   : unsigned(7 downto 0) := (others => '0');
    signal s_ja   : unsigned(7 downto 0);
    signal s_jq, s_jr : std_logic_vector(7 downto 0) := (others => '0');
    signal s_ut   : unsigned(23 downto 0) := (others => '0');
    signal s_cy   : unsigned(7 downto 0) := (others => '0');
    signal s_u1, s_u1b, s_u1c : unsigned(19 downto 0) := (others => '0');
    type t_d8 is array (natural range <>) of unsigned(7 downto 0);
    type t_d6 is array (natural range <>) of unsigned(5 downto 0);
    signal s_cyd  : t_d8(20 to 26) := (others => (others => '0'));
    signal s_cohd : t_d6(19 to 26) := (others => (others => '0'));
    signal s_cx   : unsigned(7 downto 0) := (others => '0');
    signal s_t1q, s_t1r : std_logic_vector(7 downto 0) := (others => '0');
    signal s_t2q, s_t2r : std_logic_vector(15 downto 0) := (others => '0');
    signal s_i3   : unsigned(7 downto 0) := (others => '0');
    signal s_t3q, s_h : std_logic_vector(15 downto 0) := (others => '0');
    -- fine layer: dashes a quarter of the size with their own row starts and hash chain
    signal s_cyl  : unsigned(2 downto 0) := (others => '0');
    signal s_cl1, s_cl0, s_cl9 : std_logic_vector(20 to 26) := (others => '0');
    signal s_j1   : unsigned(9 downto 0) := (others => '0');
    signal s_jf   : unsigned(7 downto 0) := (others => '0');
    signal s_cxf  : unsigned(9 downto 0) := (others => '0');
    signal s_xh1, s_xh0 : std_logic_vector(23 to 26) := (others => '0');
    signal s_qx, s_qfx : std_logic_vector(22 to 26) := (others => '0');
    signal s_q27, s_q28, s_q29 : std_logic_vector(3 downto 0) := (others => '0');
    signal s_f1q, s_f1r : std_logic_vector(7 downto 0) := (others => '0');
    signal s_f2q, s_f2r : std_logic_vector(7 downto 0) := (others => '0');
    signal s_i3f  : unsigned(7 downto 0) := (others => '0');
    signal s_f3q, s_hf : std_logic_vector(15 downto 0) := (others => '0');
    signal s_s1, s_s2, s_s3 : unsigned(1 downto 0) := (others => '0');

    -- mix
    signal s_ti   : unsigned(1 downto 0) := (others => '0');
    signal s_tz, s_half, s_half31 : std_logic := '0';
    signal s_add  : signed(10 downto 0) := (others => '0');
    signal s_yr   : unsigned(9 downto 0) := (others => '0');
    signal s_ya   : signed(10 downto 0) := (others => '0');
    signal s_pl   : signed(14 downto 0) := (others => '0');
    signal s_ph   : signed(15 downto 0) := (others => '0');
    signal s_my   : signed(10 downto 0) := (others => '0');
    signal s_ys   : signed(11 downto 0) := (others => '0');
    signal s_yo, s_w1, s_w2, s_fy : unsigned(9 downto 0) := (others => '0');
    signal s_ur, s_vr : unsigned(9 downto 0) := (others => '0');
    signal s_cph, s_cph32, s_cph33, s_cph34 : std_logic := '0';
    signal s_ca   : signed(9 downto 0) := (others => '0');
    signal s_cl   : signed(13 downto 0) := (others => '0');
    signal s_ch   : signed(14 downto 0) := (others => '0');
    signal s_cm   : signed(9 downto 0) := (others => '0');
    signal s_uo, s_vo : unsigned(9 downto 0) := (others => '0');
    type t_sy is array (28 to 35) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_cv, s_mv : std_logic := '0';
    signal s_h1, s_h2, s_h3 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_ang, s_d8 : unsigned(7 downto 0) := (others => '0');
    signal s_spd  : signed(9 downto 0) := (others => '0');
    signal s_v8   : unsigned(8 downto 0) := (others => '0');
    signal s_g    : unsigned(4 downto 0) := (others => '0');
    signal s_code : unsigned(1 downto 0) := (others => '0');
    signal s_km2  : unsigned(3 downto 0) := (others => '0');
    signal s_mn_e, s_mx_e, s_rng : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(9 downto 0) := (others => '0');
    signal s_seed : unsigned(7 downto 0) := (others => '0');

    subtype t_st is unsigned(4 downto 0);
    constant ST_IDLE : t_st := to_unsigned(0, 5);
    constant ST_MUL  : t_st := to_unsigned(1, 5);
    constant ST_W2   : t_st := to_unsigned(2, 5);
    constant ST_W1   : t_st := to_unsigned(3, 5);
    constant ST_A0   : t_st := to_unsigned(4, 5);
    constant ST_A1   : t_st := to_unsigned(5, 5);
    constant ST_A3   : t_st := to_unsigned(6, 5);
    constant ST_A6   : t_st := to_unsigned(7, 5);
    constant ST_A9   : t_st := to_unsigned(8, 5);
    constant ST_A12  : t_st := to_unsigned(9, 5);
    constant ST_A13  : t_st := to_unsigned(10, 5);
    constant ST_A14  : t_st := to_unsigned(11, 5);
    constant ST_A17  : t_st := to_unsigned(12, 5);
    constant ST_A18  : t_st := to_unsigned(13, 5);
    constant ST_A19  : t_st := to_unsigned(14, 5);
    constant ST_A20  : t_st := to_unsigned(15, 5);
    constant ST_HP0  : t_st := to_unsigned(16, 5);
    constant ST_HP1  : t_st := to_unsigned(17, 5);
    constant ST_C0   : t_st := to_unsigned(18, 5);
    constant ST_C3   : t_st := to_unsigned(19, 5);
    constant ST_C4   : t_st := to_unsigned(20, 5);
    constant ST_C5   : t_st := to_unsigned(21, 5);
    constant ST_C8   : t_st := to_unsigned(22, 5);
    constant ST_C9   : t_st := to_unsigned(23, 5);
    constant ST_C10  : t_st := to_unsigned(24, 5);
    constant ST_C11  : t_st := to_unsigned(25, 5);
    constant ST_C12  : t_st := to_unsigned(26, 5);
    constant ST_L0   : t_st := to_unsigned(27, 5);
    constant ST_L1   : t_st := to_unsigned(28, 5);
    constant ST_L2   : t_st := to_unsigned(29, 5);
    constant ST_DONE : t_st := to_unsigned(30, 5);

    signal s_st, s_ret : t_st := (others => '0');
    signal s_on   : std_logic := '0';
    signal s_mcnt : unsigned(3 downto 0) := (others => '0');
    signal s_ma   : signed(16 downto 0) := (others => '0');
    signal s_mb   : signed(11 downto 0) := (others => '0');
    signal s_acc  : signed(17 downto 0) := (others => '0');
    signal s_lo   : std_logic_vector(11 downto 0) := (others => '0');
    signal s_r16a, s_r8a : unsigned(8 downto 0) := (others => '0');
    signal s_r16q, s_r16r : std_logic_vector(15 downto 0) := (others => '0');
    signal s_r8q, s_r8r : std_logic_vector(7 downto 0) := (others => '0');
    signal s_incx, s_incy : unsigned(15 downto 0) := (others => '0');
    signal s_wsc  : unsigned(10 downto 0) := (others => '0');
    signal s_phi  : unsigned(15 downto 0) := (others => '0');
    signal s_aq, s_bq : signed(15 downto 0) := (others => '0');
    signal s_th   : unsigned(7 downto 0) := (others => '0');
    signal s_cohn : unsigned(5 downto 0) := (others => '0');
    signal s_nx, s_ny : unsigned(19 downto 0) := (others => '0');
    signal s_c    : unsigned(5 downto 0) := (others => '0');
    signal s_owe, s_lwe : std_logic := '0';
    signal s_f    : unsigned(7 downto 0) := (others => '0');
    signal s_lc   : unsigned(3 downto 0) := (others => '0');
    signal s_err  : unsigned(8 downto 0) := (others => '0');

    -- mix levels
    signal s_sq   : std_logic_vector(5 downto 1) := (others => '0');
    signal s_g0, s_gc : unsigned(8 downto 0) := (others => '0');
    signal s_r0, s_r1, s_r2, s_r3, s_ra : signed(10 downto 0) := (others => '0');
    signal s_e8   : unsigned(6 downto 0) := (others => '0');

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
                when 0 | 4 | 8 | 12 => s_sd <= '1'; s_varx <= "0010"; s_vstep_x <= "100";
                when 5 | 6 | 14     => s_sd <= '0'; s_varx <= "0001"; s_vstep_x <= "011";
                when others         => s_sd <= '0'; s_varx <= "0000"; s_vstep_x <= "010";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 5 | 6 | 14 => s_vary <= "0100";   -- 720p
                when 1 | 2 | 10 => s_vary <= "0101";   -- 1080i
                when 4          => s_vary <= "0110";   -- 480p
                when 12         => s_vary <= "0111";   -- 576p
                when 0          => s_vary <= "1000";   -- 480i
                when 8          => s_vary <= "1001";   -- 576i
                when others     => s_vary <= "0011";   -- 1080p
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_varw <= "1010"; s_rate <= "000";   -- 60 fields
                when 1 | 5 | 8 | 12          => s_varw <= "1011"; s_rate <= "001";   -- 50
                when 11                      => s_varw <= "1101"; s_rate <= "011";   -- 25
                when 3 | 9                   => s_varw <= "1110"; s_rate <= "100";   -- 24
                when others                  => s_varw <= "1100"; s_rate <= "010";   -- 30
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input side: latch, field detect, Osc source, alignment rings
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- c1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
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
            if v_u2(9) = '1' then v_t4 := not v_u2(8 downto 1); else v_t4 := v_u2(8 downto 1); end if;
            if v_u1(10) = '1' then v_t5 := not v_u1(9 downto 2); else v_t5 := v_u1(9 downto 2); end if;
            if s_sw(4) = '1' then
                s2_y <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);
                s2_u <= to_unsigned(256, 10) + resize(v_t4 & '0', 10);
                s2_v <= to_unsigned(256, 10) + resize(v_t5 & '0', 10);
            else
                s2_y <= s1_y;
                s2_u <= s1_u;
                s2_v <= s1_v;
            end if;
            s2_hs <= s1_hs;
            s2_vs <= s1_vs;
            s2_fn <= s1_fn;

            s_wp <= s_wp + 1;
        end if;
    end process;

    p_rry : process(clk)
    begin
        if rising_edge(clk) then
            r_ry(to_integer(s_wp)) <= "000" & s2_fn & s2_vs & s2_hs & std_logic_vector(s2_y);
            s_ry_q <= r_ry(to_integer(s_wp - C_N_Y));
        end if;
    end process;

    p_rruv : process(clk)
    begin
        if rising_edge(clk) then
            r_ruv(to_integer(s_wp)) <= "000000" & std_logic_vector(s2_v) & "000000" & std_logic_vector(s2_u);
            s_ruv_q <= r_ruv(to_integer(s_wp - C_N_UV));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Soft picture: box along the line, one-pole average down the screen
    ---------------------------------------------------------------------------
    p_box : process(clk)
        variable v_sy, v_su, v_sv : unsigned(9 downto 0);
        variable v_a : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- c3: box of 4 (2 at SD); s_pra is the box being gathered
            s_bdump <= '0';
            v_sy := s_acy + resize(s2_y(9 downto 2), 10);
            v_su := s_acu + resize(s2_u(9 downto 2), 10);
            v_sv := s_acv + resize(s2_v(9 downto 2), 10);
            if s_av(2) = '1' then
                if s_q = "11" or (s_sd = '1' and s_q(0) = '1') then
                    s_q   <= "00";
                    s_acy <= (others => '0');
                    s_acu <= (others => '0');
                    s_acv <= (others => '0');
                    s_bdump <= '1';
                    s_pwa <= s_pra;
                    s_pra <= s_pra + 1;
                    if s_sd = '1' then
                        s_bx_y <= v_sy(8 downto 1);
                        s_bx_u <= v_su(8 downto 1);
                        s_bx_v <= v_sv(8 downto 1);
                    else
                        s_bx_y <= v_sy(9 downto 2);
                        s_bx_u <= v_su(9 downto 2);
                        s_bx_v <= v_sv(9 downto 2);
                    end if;
                else
                    s_q   <= s_q + 1;
                    s_acy <= v_sy;
                    s_acu <= v_su;
                    s_acv <= v_sv;
                end if;
            else
                s_q   <= "00";
                s_acy <= (others => '0');
                s_acu <= (others => '0');
                s_acv <= (others => '0');
                s_pra <= (others => '0');
            end if;

            -- c4: average with the line above
            if s_bdump = '1' then
                v_a := resize(unsigned(s_pqr(7 downto 0)), 9) + resize(s_bx_y, 9) + 1;
                s_sm_y <= v_a(8 downto 1);
                v_a := resize(unsigned(s_pqr(15 downto 8)), 9) + resize(s_bx_u, 9) + 1;
                s_sm_u <= v_a(8 downto 1);
                v_a := resize(unsigned(s_pqr(23 downto 16)), 9) + resize(s_bx_v, 9) + 1;
                s_sm_v <= v_a(8 downto 1);
            end if;
            s_smv <= s_bdump;
            s_pwe <= s_bdump;

            -- darkest and brightest of the field
            if s_fld = '1' then
                s_mn_m <= (others => '1');
                s_mx_m <= (others => '0');
            elsif s_smv = '1' then
                if s_sm_y < s_mn_m then
                    s_mn_m <= s_sm_y;
                end if;
                if s_sm_y > s_mx_m then
                    s_mx_m <= s_sm_y;
                end if;
            end if;
        end if;
    end process;

    p_rpic : process(clk)
    begin
        if rising_edge(clk) then
            if s_pwe = '1' then
                r_pic(to_integer(s_pwa)) <= std_logic_vector(s_sm_v) & std_logic_vector(s_sm_u)
                                            & std_logic_vector(s_sm_y);
            end if;
            s_pq  <= r_pic(to_integer(s_pra));
            s_pqr <= s_pq;
        end if;
    end process;

    p_rlut : process(clk)
    begin
        if rising_edge(clk) then
            if s_lwe = '1' then
                r_lut(to_integer(s_f)) <= "000000000000" & std_logic_vector(s_lc);
            end if;
            s_lq <= r_lut(to_integer(s_sm_y));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Class of the soft picture (changes once a box): grey level or hue sector
    ---------------------------------------------------------------------------
    p_cls : process(clk)
        variable v_m5   : unsigned(9 downto 0);
        variable v_half : std_logic;
        variable v_len  : unsigned(7 downto 0);
        variable v_q    : unsigned(1 downto 0);
        variable v_x    : std_logic;
    begin
        if rising_edge(clk) then
            -- grey: table out c5, c6, c7
            s_lqr <= unsigned(s_lq(3 downto 0));
            s_lq7 <= s_lqr;

            -- c5: sign and size of each chroma axis
            s_su <= not s_sm_u(7);
            if s_sm_u(7) = '1' then s_au <= s_sm_u(6 downto 0); else s_au <= not s_sm_u(6 downto 0); end if;
            s_sv <= not s_sm_v(7);
            if s_sm_v(7) = '1' then s_avm <= s_sm_v(6 downto 0); else s_avm <= not s_sm_v(6 downto 0); end if;
            -- c6: larger and smaller
            if s_avm > s_au then
                s_mx <= s_avm; s_mn <= s_au; s_swp <= '1';
            else
                s_mx <= s_au; s_mn <= s_avm; s_swp <= '0';
            end if;
            s_su6 <= s_su;
            s_sv6 <= s_sv;
            -- c7: sector (16 round the wheel) and strength (0..3)
            v_m5 := resize(s_mn & "00", 10) + resize(s_mn, 10);
            if v_m5 > resize(s_mx & '0', 10) then v_half := '1'; else v_half := '0'; end if;
            v_q := s_swp & (s_swp xor v_half);
            v_x := s_su6 xor s_sv6;
            s_hs <= s_sv6 & v_x & (v_q(1) xor v_x) & (v_q(0) xor v_x);
            v_len := resize(s_mx, 8) + resize(s_mn(6 downto 1), 8);
            if v_len >= 30 then
                s_hm <= "11";
            elsif v_len >= 18 then
                s_hm <= "10";
            elsif v_len >= 6 then
                s_hm <= "01";
            else
                s_hm <= "00";
            end if;
            -- c8
            if s_code = "10" then
                s_cq <= s_hs & s_hm;
            else
                s_cq <= "00" & s_lq7;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Block grid: one class per dash-sized block, held down the block row
    ---------------------------------------------------------------------------
    p_grid : process(clk)
        variable v_ub : unsigned(25 downto 0);
    begin
        if rising_edge(clk) then
            -- c14: block position
            if s_av(13) = '1' then
                if s_av(14) = '0' then
                    s_ub <= "0000000000" & s_jb & "00000000";
                    s_bs <= '1';
                else
                    v_ub := s_ub + resize(s_incx, 26);
                    s_ub <= v_ub;
                    s_bs <= v_ub(16) xor s_ub(16);
                end if;
            else
                s_bs <= '0';
            end if;
            -- c15: the block's class
            if s_bs = '1' then
                s_cb <= s_cq;
            end if;
            s_bx15 <= s_ub(25 downto 16);
            s_hwe  <= s_fr and s_av(14);
            -- c16: first line of a block row writes, the others read
            if s_fr = '1' then
                s_cp <= s_cb;
            else
                s_cp <= unsigned(s_hq(5 downto 0));
            end if;
        end if;
    end process;

    p_rhold : process(clk)
    begin
        if rising_edge(clk) then
            if s_hwe = '1' then
                r_hold(to_integer(s_bx15)) <= "00" & std_logic_vector(s_cb);
            end if;
            s_hq <= r_hold(to_integer(s_ub(25 downto 16)));
        end if;
    end process;

    s_oa <= s_c when s_on = '1' else s_cp;

    p_roff : process(clk)
    begin
        if rising_edge(clk) then
            if s_owe = '1' then
                r_off(to_integer(s_c)) <= "00" & std_logic_vector(s_cohn) & std_logic_vector(s_ny)
                                          & std_logic_vector(s_nx);
            end if;
            s_oq <= r_off(to_integer(s_oa));
            s_or <= s_oq;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Static: dash coordinates, hash
    ---------------------------------------------------------------------------
    s_ja <= s_cy when s_av(19) = '1' else s_v(23 downto 16);

    p_tex : process(clk)
        variable v_v  : unsigned(23 downto 0);
        variable v_dy : unsigned(19 downto 0);
        variable v_ux : unsigned(19 downto 0);
        variable v_i  : unsigned(7 downto 0);
        variable v_cf : unsigned(9 downto 0);
        variable v_jx : unsigned(9 downto 0);
        variable v_uf : unsigned(19 downto 0);
        variable v_lo : unsigned(7 downto 0);
        variable v_hm : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- dash rows down the screen: one step after each line has passed c19
            if s_fld = '1' then
                s_v  <= (others => '0');
                s_fr <= '1';
            elsif s_av(19) = '1' and s_av(18) = '0' then
                v_v := s_v + resize(s_incy, 24);
                s_v  <= v_v;
                s_fr <= v_v(16) xor s_v(16);
            end if;
            -- the start of this row of blocks, read in horizontal blanking
            s_jq <= C_JIT(to_integer(s_ja));
            s_jr <= s_jq;
            if s_av(19) = '0' and s_av(21) = '0' then
                s_jb <= unsigned(s_jr);
            end if;

            -- c18: dash position along the line
            if s_av(17) = '1' then
                if s_av(18) = '0' then
                    s_ut <= (others => '0');
                else
                    s_ut <= s_ut + resize(s_incx, 24);
                end if;
            end if;
            -- c19: less the sheet's offset
            v_dy := s_v(23 downto 4) - unsigned(s_or(39 downto 20));
            s_cy <= v_dy(19 downto 12);
            s_cyl <= v_dy(11 downto 9);
            s_u1 <= s_ut(23 downto 4) - unsigned(s_or(19 downto 0));
            s_cohd(19) <= unsigned(s_or(45 downto 40));
            for i in 20 to 26 loop
                s_cohd(i) <= s_cohd(i - 1);
            end loop;
            s_cyd(20) <= s_cy;
            for i in 21 to 26 loop
                s_cyd(i) <= s_cyd(i - 1);
            end loop;
            -- c20, c21: the row's own start arrives
            s_u1b <= s_u1;
            s_u1c <= s_u1b;
            -- c22: dash column
            v_ux := s_u1c + resize(unsigned(s_jr) & "0000", 20);
            s_cx <= v_ux(19 downto 12);

            -- fine layer. Its rows are a quarter of a dash high; each starts at its own place (c20, c21: a small
            -- hash of the row, no table). s_q27..29 carry which quarter of the dash and which quarter of the fine
            -- dash this pixel is in
            v_cf := s_cy & s_cyl(2 downto 1);
            s_j1 <= v_cf + shift_left(v_cf, 1) + shift_left(v_cf, 3) + to_unsigned(16#155#, 10);
            v_jx := s_j1 xor shift_right(s_j1, 4);
            v_jx := v_jx + shift_left(v_jx, 5) + shift_left(v_jx, 7);
            s_jf <= v_jx(9 downto 2);
            s_cl1 <= s_cyl(2) & s_cl1(20 to 25);
            s_cl0 <= s_cyl(1) & s_cl0(20 to 25);
            s_cl9 <= s_cyl(0) & s_cl9(20 to 25);
            -- c22: fine column (10 bits) and which half of the big dash this is
            v_uf := s_u1c + shift_left(resize(s_jf, 20), 2);
            s_cxf <= v_uf(19 downto 10);
            s_xh1 <= s_cxf(9) & s_xh1(23 to 25);
            s_xh0 <= s_cxf(8) & s_xh0(23 to 25);
            s_qx  <= v_ux(11) & s_qx(22 to 25);
            s_qfx <= v_uf(9) & s_qfx(22 to 25);
            -- fine hash: column -> c24, with the row -> c26, word -> c29
            s_f1q <= C_F1(to_integer(s_cxf(7 downto 0)));
            s_f1r <= s_f1q;
            v_lo  := s_cyd(24)(5 downto 0) & s_cl1(24) & s_cl0(24);
            s_f2q <= C_F2(to_integer(unsigned(s_f1r) xor v_lo));
            s_f2r <= s_f2q;
            v_lo  := s_cyd(26)(5 downto 0) & s_cl1(26) & s_cl0(26);
            v_hm  := (others => '0');
            v_hm(7) := s_xh1(26);
            v_hm(6) := s_xh0(26);
            v_hm(5 downto 4) := s_cyd(26)(7 downto 6);
            s_i3f <= unsigned(s_f2r) xor f_rot3(v_lo) xor v_hm;
            s_f3q <= C_F3(to_integer(s_i3f));
            s_hf  <= s_f3q;
            s_q27 <= s_cl1(26) & s_qx(26) & s_cl9(26) & s_qfx(26);
            s_q28 <= s_q27;
            s_q29 <= s_q28;

            -- hash: column -> c24, with the row -> c26, riding draw -> c27, dot -> c29
            s_t1q <= C_T1(to_integer(s_cx));
            s_t1r <= s_t1q;
            s_t2q <= C_T2(to_integer(unsigned(s_t1r) xor s_cyd(24)));
            s_t2r <= s_t2q;
            v_i := unsigned(s_t2r(7 downto 0)) xor f_rot3(s_cyd(26));
            if unsigned(s_t2r(13 downto 8)) > s_cohd(26) then
                v_i := v_i xor s_seed;        -- not riding: drawn again every field
            end if;
            s_i3  <= v_i;
            s_t3q <= C_T3(to_integer(s_i3));
            s_h   <= s_t3q;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Mix and output
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_t  : signed(10 downto 0);
        variable v_m  : signed(10 downto 0);
        variable v_p  : signed(19 downto 0);
        variable v_c  : unsigned(9 downto 0);
        variable v_q  : signed(18 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_dot : std_logic;
        variable v_d1, v_d2, v_d3 : unsigned(2 downto 0);
        variable v_fl : std_logic;
    begin
        if rising_edge(clk) then
            -- luma: ring out c28, less black c29, x (1 - Vanish) c30..c31
            s_yr <= unsigned(s_ry_q(9 downto 0));
            s_ya <= signed(resize(s_yr, 11)) - to_signed(64, 11);
            s_pl <= f_mul(s_ya, s_g0(3 downto 0));
            s_ph <= f_mul(s_ya, s_g0(8 downto 4));
            v_p  := resize(s_pl, 20) + shift_left(resize(s_ph, 20), 4);
            s_my <= v_p(18 downto 8);

            -- c30: which level this dot adds
            if unsigned(s_h(15 downto 8)) < 20 then v_dot := '1'; else v_dot := '0'; end if;
            -- Static at four sizes: the dash, its quarters, the fine dash (a quarter of the size, own grid) and
            -- the fine dash's quarters. Each of the last three flips the dot when its own 3-bit draw is under its
            -- strength (0, 1 or 2 eighths, set once a field from the size of its cells in real pixels), so every
            -- Grain setting keeps fine random detail and no large area is one colour.
            case s_q29(3 downto 2) is
                when "00"   => v_d1 := unsigned(s_h(3 downto 1));
                when "01"   => v_d1 := unsigned(s_h(6 downto 4));
                when "10"   => v_d1 := unsigned(s_h(9 downto 7));
                when others => v_d1 := unsigned(s_h(12 downto 10));
            end case;
            v_d2 := unsigned(s_hf(15 downto 13));
            case s_q29(1 downto 0) is
                when "00"   => v_d3 := s_hf(8) & unsigned(s_hf(1 downto 0));
                when "01"   => v_d3 := s_hf(9) & unsigned(s_hf(3 downto 2));
                when "10"   => v_d3 := s_hf(10) & unsigned(s_hf(5 downto 4));
                when others => v_d3 := s_hf(11) & unsigned(s_hf(7 downto 6));
            end case;
            v_fl := '0';
            if v_d1 < resize(s_s1, 3) then v_fl := not v_fl; end if;
            if v_d2 < resize(s_s2, 3) then v_fl := not v_fl; end if;
            if v_d3 < resize(s_s3, 3) then v_fl := not v_fl; end if;
            if s_sw(1) = '1' then
                s_ti   <= unsigned(s_h(2 downto 1));
                s_tz   <= not v_dot;
                s_half <= v_dot;
            else
                s_ti   <= '0' & (s_h(0) xor v_fl);
                s_tz   <= '0';
                s_half <= '0';
            end if;
            -- c31
            case s_ti is
                when "00"   => v_t := s_r0;
                when "01"   => v_t := s_r1;
                when "10"   => v_t := s_r2;
                when others => v_t := s_r3;
            end case;
            if s_tz = '1' then
                v_t := to_signed(64, 11);
            end if;
            s_add    <= v_t;
            s_half31 <= s_half;
            -- c32
            if s_half31 = '1' then
                v_m := shift_right(s_my, 1);
            else
                v_m := s_my;
            end if;
            s_ys <= resize(v_m, 12) + resize(s_add, 12);
            -- c33
            if s_ys < 64 then
                s_yo <= to_unsigned(64, 10);
            elsif s_ys > 940 then
                s_yo <= to_unsigned(940, 10);
            else
                s_yo <= unsigned(s_ys(9 downto 0));
            end if;
            -- c35: [1 2 1] / 4
            s_w1 <= s_yo;
            s_w2 <= s_w1;
            v_s  := resize(s_yo, 12) + resize(s_w1 & '0', 12) + resize(s_w2, 12) + 2;
            s_fy <= v_s(11 downto 2);

            -- chroma: ring out c31; one multiplier, U on even pixels, V on odd
            s_ur <= unsigned(s_ruv_q(9 downto 0));
            s_vr <= unsigned(s_ruv_q(25 downto 16));
            if s_av(30) = '1' and s_av(31) = '1' then
                s_cph <= not s_cph;
            else
                s_cph <= '0';
            end if;
            if s_cph = '0' then v_c := s_ur; else v_c := s_vr; end if;
            s_ca    <= signed((not v_c(9)) & v_c(8 downto 0));
            s_cph32 <= s_cph;
            s_cl    <= f_mul(s_ca, s_gc(3 downto 0));
            s_ch    <= f_mul(s_ca, s_gc(8 downto 4));
            s_cph33 <= s_cph32;
            v_q     := resize(s_cl, 19) + shift_left(resize(s_ch, 19), 4);
            s_cm    <= v_q(17 downto 8);
            s_cph34 <= s_cph33;
            if s_cph34 = '0' then
                s_uo <= unsigned((not s_cm(9)) & s_cm(8 downto 0));
            else
                s_vo <= unsigned((not s_cm(9)) & s_cm(8 downto 0));
            end if;

            -- syncs: ring out c28
            s_sy(28) <= s_ry_q(12 downto 10);
            for i in 29 to 35 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;

            -- c36: gate
            if s_av(35) = '1' then
                s_out.y <= std_logic_vector(s_fy);
                s_out.u <= std_logic_vector(s_vo);
                s_out.v <= std_logic_vector(s_uo);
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
    -- Mix levels, once a field. s_r0..s_r3 already include black (64).
    --   Static: r0 = dark dash, r1 = light dash
    --   Stars:  r0..r3 = the four star brightnesses
    ---------------------------------------------------------------------------
    p_lvl : process(clk)
        variable v_ta, v_tb : unsigned(8 downto 0);
        variable v_e : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_sq <= s_fld & s_sq(5 downto 2);
            if s_sq(5) = '1' then
                s_g0 <= to_unsigned(256, 9) - s_v8;
                if s_sw(2) = '1' then
                    s_gc <= to_unsigned(256, 9);
                    v_ta := s_v8;
                    v_tb := (others => '0');
                    v_e  := to_unsigned(496, 10);
                else
                    s_gc <= to_unsigned(256, 9) - s_v8;
                    v_ta := "00" & s_v8(8 downto 2);
                    v_tb := "00" & s_v8(8 downto 2);
                    v_e  := to_unsigned(496, 10) + resize(s_v8, 10) - resize(s_v8(8 downto 2), 10);
                end if;
                if s_sw(1) = '0' then
                    s_r0 <= to_signed(-32, 11) + signed(resize(s_v8(8 downto 3), 11)) + signed(resize(v_ta, 11));
                    s_r1 <= to_signed(160, 11) + signed(resize(s_v8 & '0', 11))
                            + signed(resize(s_v8(8 downto 3), 11)) + signed(resize(v_tb, 11));
                else
                    s_ra <= signed(resize(v_e, 11)) + to_signed(64, 11);
                    s_e8 <= v_e(9 downto 3);
                end if;
            elsif s_sw(1) = '1' and (s_sq(4) = '1' or s_sq(3) = '1' or s_sq(2) = '1' or s_sq(1) = '1') then
                s_r3 <= s_r2;
                s_r2 <= s_r1;
                s_r1 <= s_r0;
                s_r0 <= s_ra;
                s_ra <= s_ra - signed(resize(s_e8, 11));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Field sequencer (starts when vertical blanking is found, every field)
    --   A  knobs, scales, the field's speed (Rock: speed x cosine of a phase)
    --   C  each class: velocity = size x (cos, sin) of its direction, added to
    --      its offset (Hue adds HP: the direction's spread x Depth)
    --   L  the grey -> level table between this field's darkest and brightest
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k    : unsigned(9 downto 0);
        variable v_mag  : unsigned(8 downto 0);
        variable v_m9   : unsigned(8 downto 0);
        variable v_e    : signed(8 downto 0);
        variable v_e2   : signed(8 downto 0);
        variable v_l    : unsigned(13 downto 0);
        variable v_b18  : signed(17 downto 0);
        variable v_sum  : signed(17 downto 0);
        variable v_sub  : std_logic;
        variable v_p    : signed(28 downto 0);
        variable v_wb, v_bb, v_dw : signed(15 downto 0);
        variable v_p7   : signed(15 downto 0);
        variable v_s4   : unsigned(3 downto 0);
        variable v_dth  : unsigned(7 downto 0);
        variable v_c7   : signed(6 downto 0);
        variable v_er   : unsigned(8 downto 0);
        variable v_ed   : signed(9 downto 0);
        variable v_go   : boolean;
        variable v_ga   : signed(6 downto 0);
    begin
        if rising_edge(clk) then
            s_owe <= '0';
            s_lwe <= '0';
            s_r16q <= C_SC(to_integer(s_r16a));
            s_r16r <= s_r16q;
            s_r8q  <= C_R8(to_integer(s_r8a));
            s_r8r  <= s_r8q;
            v_p  := s_acc(16 downto 0) & signed(s_lo);
            v_go := false;

            if s_fld = '1' then
                -- knobs; the stepped ones hold inside +-3 counts
                v_k := unsigned(registers_in(0));
                if s_cv = '0' or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if s_cv = '0' or f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_cv = '0' or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                s_cv  <= '1';
                s_ang <= unsigned(registers_in(3)(9 downto 2));
                s_d8  <= unsigned(registers_in(5)(9 downto 2));
                s_sw  <= registers_in(6)(4 downto 0);
                v_k := unsigned(registers_in(7));
                s_v8 <= resize(v_k(9 downto 2), 9) + ("00000000" & v_k(1));
                -- Speed: still inside +-20 of centre, then +-245
                v_k := unsigned(registers_in(4));
                if v_k(9) = '1' then v_mag := v_k(8 downto 0); else v_mag := not v_k(8 downto 0); end if;
                if v_mag < 20 then
                    s_spd <= (others => '0');
                else
                    v_m9 := v_mag - 20;
                    if v_k(9) = '1' then
                        s_spd <= signed(resize(v_m9(8 downto 1), 10));
                    else
                        s_spd <= -signed(resize(v_m9(8 downto 1), 10));
                    end if;
                end if;
                -- darkest and brightest, eased (the first reading is taken whole)
                if s_mx_m > s_mn_m then
                    if s_mv = '0' then
                        s_mn_e <= s_mn_m;
                        s_mx_e <= s_mx_m;
                        s_mv   <= '1';
                    else
                        v_e  := signed('0' & s_mn_m) - signed('0' & s_mn_e);
                        v_e2 := shift_right(v_e, 2);
                        s_mn_e <= s_mn_e + unsigned(v_e2(7 downto 0));
                        v_e  := signed('0' & s_mx_m) - signed('0' & s_mx_e);
                        v_e2 := shift_right(v_e, 2);
                        s_mx_e <= s_mx_e + unsigned(v_e2(7 downto 0));
                    end if;
                end if;
                s_fc   <= s_fc + 1;
                s_seed <= s_seed(6 downto 0) & (not (s_seed(7) xor s_seed(5) xor s_seed(4) xor s_seed(3)));
                s_on   <= '1';
                s_st   <= ST_A0;
            else
                case s_st is
                    when ST_MUL =>
                        v_b18 := (others => '0');
                        if s_mb(0) = '1' then
                            v_b18 := resize(s_ma, 18);
                        end if;
                        if s_mcnt = 0 then v_sub := s_mb(0); else v_sub := '0'; end if;
                        v_sum := f_addsub(s_acc, v_b18, v_sub);
                        s_lo  <= v_sum(0) & s_lo(11 downto 1);
                        s_acc <= shift_right(v_sum, 1);
                        s_mb  <= '0' & s_mb(11 downto 1);
                        if s_mcnt = 0 then
                            s_st <= s_ret;
                        else
                            s_mcnt <= s_mcnt - 1;
                        end if;

                    when ST_W2 =>
                        s_st <= ST_W1;
                    when ST_W1 =>
                        s_st <= s_ret;

                    when ST_A0 =>
                        s_g <= s_h1(9 downto 5);
                        if s_h2(9 downto 2) = "00000000" then
                            s_code <= s_h2(1 downto 0);
                        else
                            s_code <= s_h2(9 downto 8);
                        end if;
                        v_l := (s_h3 & "0000") - resize(s_h3, 14);
                        s_km2 <= v_l(13 downto 10);
                        v_e := signed('0' & s_mx_e) - signed('0' & s_mn_e);
                        if v_e < 20 then
                            s_rng <= to_unsigned(20, 8);
                        else
                            s_rng <= unsigned(v_e(7 downto 0));
                        end if;
                        s_st <= ST_A1;
                    when ST_A1 =>
                        -- flip strengths of the three finer layers, by the size of their cells in real pixels
                        -- (Grain step less 5 at 720p, 9 at SD): off under 1.7 pixels, 1/8 to 2.2, 2/8 to 4.1 (the
                        -- layer that reads as the static), 1/8 above (a clump inside bigger clumps)
                        v_ga := signed(resize(s_g, 7));
                        if s_varx(1) = '1' then
                            v_ga := v_ga - 9;
                        elsif s_varx(0) = '1' then
                            v_ga := v_ga - 5;
                        end if;
                        if v_ga < 7 then     s_s1 <= "00";
                        elsif v_ga < 10 then s_s1 <= "01";
                        elsif v_ga < 18 then s_s1 <= "10";
                        else                 s_s1 <= "01";
                        end if;
                        if v_ga < 15 then    s_s2 <= "00";
                        elsif v_ga < 18 then s_s2 <= "01";
                        elsif v_ga < 26 then s_s2 <= "10";
                        else                 s_s2 <= "01";
                        end if;
                        if v_ga < 24 then    s_s3 <= "00";
                        elsif v_ga < 27 then s_s3 <= "01";
                        else                 s_s3 <= "10";
                        end if;
                        s_r16a <= s_varx & s_g;
                        s_ret <= ST_A3; s_st <= ST_W2;
                    when ST_A3 =>
                        s_incx <= unsigned(s_r16r);
                        s_r16a <= s_vary & s_g;
                        s_ret <= ST_A6; s_st <= ST_W2;
                    when ST_A6 =>
                        s_incy <= unsigned(s_r16r);
                        s_r16a <= s_varw & s_g;
                        s_ret <= ST_A9; s_st <= ST_W2;
                    when ST_A9 =>
                        s_wsc  <= unsigned(s_r16r(10 downto 0));
                        s_r16a <= "111100" & s_rate;
                        s_ret <= ST_A12; s_st <= ST_W2;
                    when ST_A12 =>
                        -- phase step of Rock = speed x rate
                        s_ma <= resize(s_spd, 17);
                        s_mb <= signed('0' & s_r16r(10 downto 0));
                        v_go := true; s_ret <= ST_A13;
                    when ST_A13 =>
                        if s_sw(0) = '1' then
                            s_phi <= s_phi + unsigned(v_p(19 downto 4));
                        end if;
                        s_st <= ST_A14;
                    when ST_A14 =>
                        if s_sw(0) = '1' then
                            s_r8a <= '0' & (s_phi(15 downto 8) + 64);
                        else
                            s_r8a <= to_unsigned(64, 9);
                        end if;
                        s_ret <= ST_A17; s_st <= ST_W2;
                    when ST_A17 =>
                        -- speed x cosine (Drift: x 127/128)
                        s_mb <= resize(signed(s_r8r), 12);
                        v_go := true; s_ret <= ST_A18;
                    when ST_A18 =>
                        -- x scale -> dashes per field, 12 fraction bits
                        s_ma <= v_p(23 downto 7);
                        s_mb <= signed('0' & s_wsc);
                        v_go := true; s_ret <= ST_A19;
                    when ST_A19 =>
                        -- x Depth
                        s_ma <= resize(v_p(19 downto 4), 17);
                        s_mb <= signed(resize(s_d8, 12));
                        v_go := true; s_ret <= ST_A20;
                    when ST_A20 =>
                        v_wb := s_ma(15 downto 0);
                        v_bb := v_p(23 downto 8);
                        s_bq <= v_bb;
                        if s_code(0) = '0' then
                            v_dw := v_wb - v_bb;
                            s_aq <= shift_right(v_dw, 1);
                        else
                            s_aq <= v_wb;
                        end if;
                        s_c <= (others => '0');
                        if s_code = "10" then s_st <= ST_HP0; else s_st <= ST_C0; end if;

                    when ST_HP0 =>
                        -- Hue: the sector's direction, about the Angle, x Depth
                        v_s4 := s_c(5 downto 2);
                        if s_km2(3) = '1' or (s_km2(2) = '1' and s_km2(1) = '1') then
                            v_dth := v_s4 & "1000";                       -- 16 directions
                        elsif s_km2(2) = '1' or s_km2(1) = '1' then
                            v_s4  := v_s4 + 1;
                            v_dth := v_s4(3 downto 1) & "00000";          -- 8
                        else
                            v_s4  := v_s4 + 2;
                            v_dth := v_s4(3 downto 2) & "000000";         -- 4
                        end if;
                        s_ma <= resize(signed('0' & s_d8), 17);
                        s_mb <= resize(signed(v_dth), 12);
                        v_go := true; s_ret <= ST_HP1;
                    when ST_HP1 =>
                        v_dth := unsigned(v_p(15 downto 8));
                        v_dth(7) := v_dth(7) xor s_sw(3);
                        s_th <= s_ang + v_dth;
                        s_st <= ST_C0;

                    when ST_C0 =>
                        if s_code = "10" then
                            s_r8a <= "1111100" & s_c(1 downto 0);
                        else
                            s_r8a <= '1' & s_km2 & s_c(3 downto 0);
                        end if;
                        s_ret <= ST_C3; s_st <= ST_W2;
                    when ST_C3 =>
                        -- class value x (speed x Depth), or x Depth alone
                        if s_code(0) = '0' then
                            s_ma <= resize(s_bq, 17);
                        else
                            s_ma <= resize(signed('0' & s_d8), 17);
                        end if;
                        s_mb <= resize(signed(s_r8r), 12);
                        v_go := true; s_ret <= ST_C4;
                    when ST_C4 =>
                        v_p7 := (others => '0');
                        v_sub := '0';
                        if s_code(0) = '0' then
                            v_p7 := v_p(22 downto 7);
                        end if;
                        if s_code = "00" then
                            v_sub := s_sw(3);
                        end if;
                        s_ma <= resize(f_addsub(s_aq, v_p7, v_sub), 17);
                        if s_code = "01" then
                            s_th <= unsigned(f_addsub(signed(s_ang), v_p(16 downto 9), s_sw(3)));
                        elsif s_code /= "10" then
                            s_th <= s_ang;
                        end if;
                        if s_code = "11" then
                            v_c7 := f_addsub(to_signed(32, 7), resize(v_p(15 downto 10), 7), s_sw(3));
                            if v_c7(6) = '1' then
                                s_cohn <= (others => '1');
                            else
                                s_cohn <= unsigned(v_c7(5 downto 0));
                            end if;
                        else
                            s_cohn <= (others => '1');
                        end if;
                        s_st <= ST_C5;
                    when ST_C5 =>
                        s_r8a <= '0' & (s_th + 64);
                        s_ret <= ST_C8; s_st <= ST_W2;
                    when ST_C8 =>
                        s_mb  <= resize(signed(s_r8r), 12);
                        s_r8a <= '0' & s_th;
                        v_go := true; s_ret <= ST_C9;
                    when ST_C9 =>
                        s_nx <= unsigned(signed(s_or(19 downto 0)) + resize(v_p(22 downto 7), 20));
                        s_mb <= resize(signed(s_r8r), 12);
                        v_go := true; s_ret <= ST_C10;
                    when ST_C10 =>
                        s_ny <= unsigned(signed(s_or(39 downto 20)) + resize(v_p(22 downto 6), 20));
                        s_st <= ST_C11;
                    when ST_C11 =>
                        s_owe <= '1';
                        s_st  <= ST_C12;
                    when ST_C12 =>
                        s_c <= s_c + 1;
                        if s_c(3 downto 0) = "1111" and (s_code /= "10" or s_c(5 downto 4) = "11") then
                            s_st <= ST_L0;
                        elsif s_code = "10" then
                            s_st <= ST_HP0;
                        else
                            s_st <= ST_C0;
                        end if;

                    when ST_L0 =>
                        s_f   <= (others => '0');
                        s_lc  <= (others => '0');
                        s_err <= (others => '0');
                        s_st  <= ST_L1;
                    when ST_L1 =>
                        s_lwe <= '1';
                        s_st  <= ST_L2;
                    when ST_L2 =>
                        if s_f >= s_mn_e then
                            v_er := s_err + resize(s_km2, 9) + 2;
                            v_ed := signed('0' & v_er) - signed(resize(s_rng, 10));
                            if v_ed(9) = '0' then
                                s_err <= unsigned(v_ed(8 downto 0));
                                if s_lc /= s_km2 + 1 then
                                    s_lc <= s_lc + 1;
                                end if;
                            else
                                s_err <= v_er;
                            end if;
                        end if;
                        s_f <= s_f + 1;
                        if s_f = 255 then s_st <= ST_DONE; else s_st <= ST_L1; end if;

                    when ST_DONE =>
                        s_on <= '0';
                        s_st <= ST_IDLE;
                    when others =>
                        null;
                end case;

                if v_go then
                    s_acc  <= (others => '0');
                    s_mcnt <= to_unsigned(11, 4);
                    s_st   <= ST_MUL;
                end if;
            end if;
        end if;
    end process;

end architecture latent;
