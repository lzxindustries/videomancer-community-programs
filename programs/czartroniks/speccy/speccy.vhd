-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- Videomancer SPECCY  v0.1.0
-- ZX Spectrum screen re-render of incoming video
--
-- Redraws the picture the way a ZX Spectrum loading screen is drawn: chunky
-- square pixels, the machine's eight saturated colours, ordered-dither
-- textures, and the attribute rule -- every 8x8-pixel cell may hold only TWO
-- colours -- which gives the look its blocky colour clash.
--
-- How it works
--   1. SAMPLE (the CGA / C64 programs' HW-proven scheme): on the first video
--      line of each pixel row, every pixel cell averages its first 2^k input
--      pixels.
--   2. QUANTIZE: camera gain (K6), chroma gain (K4), YCbCr -> RGB by
--      shift-adds, then each channel is cut to one bit against the Level
--      threshold (K3) plus an ordered-dither offset (pattern K2, depth P12).
--      Night (S9) switches blue on 220 codes early and turns white into
--      yellow: black -> blue -> yellow tones, the reference picture's
--      palette.  The 3-bit colour goes into a per-column line buffer.
--   3. ATTRIBUTES: the same 3-bit colours are counted per 8x8 cell (an
--      8-bin histogram per cell column in block RAM, added to once per
--      sample line by a pipelined read-modify-write).  After every sample
--      line a small scanner takes the two most frequent colours and writes
--      them (plus the BRIGHT bit) to an attribute map: two banks, ping-pong
--      by field, so the picture always reads last field's finished map.
--   4. DISPLAY: every output pixel reads its column's colour and its cell's
--      attribute and shows whichever of the two cell colours is nearer
--      (distance = (colour xor candidate) read as a G,R,B-weighted number).
--      Palette lookup, a [1 2 1]/4 horizontal smoothing on Y/U/V (the HD
--      HDMI bar guard), blanking gate.
--
-- Resolution: pixel sizes are virtual 1080-line units (4 / 6 / 8 / 12 / 16),
-- stepped per pixel and per field line from the video timing ID, so the
-- grid is the same fraction of the screen at SD, 720p and 1080p and pixels
-- stay square on a 4:3 SD screen.  "ZX" (6 units) is 320x180 pixels on a
-- 16:9 raster and 240x180 on 4:3 (the real machine: 256x192).
--
-- Colour: internals are BT.601 (Cb, Cr).  The hardware labels chroma
-- swapped (data.u = Cr), handled once at the input mux and once at the
-- palette output, and flipped on any line whose hsync->avid parity differs
-- from the usual one (the encoders pair Cb/Cr by counting from hsync).
--
-- Latency: 11 clocks in every mode, + 1 IO-align register = 12.
--
-- License: GPL-3.0
-- Author: Claude (Anthropic)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture speccy of program_top is

  constant C_PROCESSING_DELAY_CLKS : natural := 12;   -- must match the TOML
  constant C_LATENCY : integer := 11;
  -- Hardware chroma labels: data.u = Cr, data.v = Cb.  (A sim-only copy may
  -- set this false to preview true hues in the BT.601 image tester.)
  constant C_UV_SWAP : boolean := true;

  signal s_io_align_in  : t_video_stream_yuv444_30b;
  signal s_io_align_pad : t_video_stream_yuv444_30b;

  -- ==========================================================================
  -- Palette: index = bright & G & R & B (the ZX colour number).  Luma black 64
  -- / white 768, chroma at nominal BT.601 amplitude; non-bright = 3/4.
  -- ==========================================================================
  type t_pal16 is array(0 to 15) of unsigned(9 downto 0);
  constant C_PY : t_pal16 := (
    to_unsigned( 64, 10), to_unsigned(124, 10), to_unsigned(222, 10), to_unsigned(282, 10),
    to_unsigned(374, 10), to_unsigned(434, 10), to_unsigned(532, 10), to_unsigned(592, 10),
    to_unsigned( 64, 10), to_unsigned(144, 10), to_unsigned(274, 10), to_unsigned(355, 10),
    to_unsigned(477, 10), to_unsigned(558, 10), to_unsigned(688, 10), to_unsigned(768, 10));
  constant C_PCB : t_pal16 := (
    to_unsigned(512, 10), to_unsigned(848, 10), to_unsigned(399, 10), to_unsigned(735, 10),
    to_unsigned(289, 10), to_unsigned(625, 10), to_unsigned(176, 10), to_unsigned(512, 10),
    to_unsigned(512, 10), to_unsigned(960, 10), to_unsigned(361, 10), to_unsigned(809, 10),
    to_unsigned(215, 10), to_unsigned(663, 10), to_unsigned( 64, 10), to_unsigned(512, 10));
  constant C_PCR : t_pal16 := (
    to_unsigned(512, 10), to_unsigned(457, 10), to_unsigned(848, 10), to_unsigned(793, 10),
    to_unsigned(231, 10), to_unsigned(176, 10), to_unsigned(567, 10), to_unsigned(512, 10),
    to_unsigned(512, 10), to_unsigned(439, 10), to_unsigned(960, 10), to_unsigned(887, 10),
    to_unsigned(137, 10), to_unsigned( 64, 10), to_unsigned(585, 10), to_unsigned(512, 10));

  -- 4x4 Bayer matrix, index = row(1:0) & col(1:0)
  type t_bayer is array(0 to 15) of integer range 0 to 15;
  constant C_BAYER : t_bayer := ( 0,  8,  2, 10,
                                 12,  4, 14,  6,
                                  3, 11,  1,  9,
                                 15,  7, 13,  5);

  -- Resolution scaling: per-mode steps from the video timing ID
  -- (registers_in(8)); see TECHNIQUES "Virtual 1080-line coordinates".
  function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
  begin
    case to_integer(unsigned(t)) is
      when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
      when 5 | 6 | 14     => return to_unsigned(3, 3);
      when others         => return to_unsigned(2, 3);
    end case;
  end function;
  function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
  begin
    case to_integer(unsigned(t)) is
      when 0          => return to_unsigned(1138, 12);  -- 480i: 2 x 1080/486
      when 4          => return to_unsigned(576, 12);   -- 480p: 1080/480
      when 8          => return to_unsigned(960, 12);   -- 576i: 2 x 1080/576
      when 12         => return to_unsigned(480, 12);   -- 576p: 1080/576
      when 5 | 6 | 14 => return to_unsigned(384, 12);   -- 720p: 1.5
      when 1 | 2 | 10 => return to_unsigned(512, 12);   -- 1080i: 2.0
      when others     => return to_unsigned(256, 12);   -- 1080p: 1.0
    end case;
  end function;

  -- 10-bit phase -> triangle 0..511
  function f_tri(p : unsigned(9 downto 0)) return unsigned is
  begin
    if p(9) = '1' then return not p(8 downto 0);
    else               return p(8 downto 0);
    end if;
  end function;

  -- ==========================================================================
  -- Signals
  -- ==========================================================================

  -- sync delay line
  type t_sr_logic is array(0 to C_LATENCY - 1) of std_logic;
  signal s_avid_sr  : t_sr_logic := (others => '0');
  signal s_hsync_sr : t_sr_logic := (others => '1');
  signal s_vsync_sr : t_sr_logic := (others => '1');
  signal s_field_sr : t_sr_logic := (others => '1');

  -- input stages R (raw) and M (source mux, BT.601 labels)
  signal r_y, r_u, r_v   : unsigned(9 downto 0) := (others => '0');
  signal m_y             : unsigned(9 downto 0) := to_unsigned(64, 10);
  signal m_cb, m_cr      : unsigned(9 downto 0) := to_unsigned(512, 10);
  signal m_avid          : std_logic := '0';
  signal m_hs, m_vs      : std_logic := '1';
  signal m_fld           : std_logic := '1';
  signal s_phs, s_pvs    : std_logic := '1';

  -- hsync -> avid parity (per line) and its usual value (saturating vote)
  signal s_dhs     : std_logic := '1';
  signal s_ptog    : std_logic := '0';
  signal s_lpar    : std_logic := '0';
  signal s_pvote   : unsigned(3 downto 0) := to_unsigned(8, 4);
  signal s_par_odd : std_logic;
  signal s_swap    : std_logic;

  -- controls (registered)
  signal s_scode    : unsigned(2 downto 0) := to_unsigned(1, 3);
  signal s_pat      : unsigned(1 downto 0) := (others => '0');
  signal s_hue      : unsigned(2 downto 0) := (others => '0');
  signal s_clash    : std_logic := '1';
  signal s_auto     : std_logic := '0';
  signal s_night    : std_logic := '1';
  signal s_bord_on  : std_logic := '0';
  signal s_osc_on   : std_logic := '0';
  signal s_size     : unsigned(4 downto 0) := to_unsigned(6, 5);
  signal s_stride   : unsigned(6 downto 0) := to_unsigned(64, 7);
  signal s_xs       : unsigned(2 downto 0) := to_unsigned(2, 3);
  signal s_ys       : unsigned(11 downto 0) := to_unsigned(256, 12);
  signal s_sd       : std_logic := '0';
  signal s_hth      : unsigned(6 downto 0) := to_unsigned(10, 7);
  signal s_h_shift  : unsigned(2 downto 0) := to_unsigned(2, 3);
  signal s_acc_lim  : unsigned(5 downto 0) := to_unsigned(4, 6);
  signal s_g6       : unsigned(6 downto 0) := to_unsigned(96, 7);     -- camera gain, 64 = 1x
  signal s_gc       : unsigned(7 downto 0) := to_unsigned(64, 8);     -- chroma gain, 64 = 1x
  signal s_gcp      : unsigned(14 downto 0) := (others => '0');
  signal s_gcc      : unsigned(6 downto 0) := to_unsigned(16, 7);     -- camera x chroma, 16 = 1x
  signal s_k27      : unsigned(14 downto 0) := (others => '0');
  signal s_amp      : unsigned(7 downto 0) := to_unsigned(255, 8);
  signal s_amp27    : unsigned(12 downto 0) := (others => '0');
  signal s_amps     : unsigned(8 downto 0) := to_unsigned(430, 9);    -- dither depth
  signal s_thr      : signed(11 downto 0) := to_signed(438, 12);      -- R / G threshold
  signal s_thrb     : signed(11 downto 0) := to_signed(438, 12);      -- B threshold
  signal s_bl, s_br : unsigned(9 downto 0) := (others => '0');        -- border, pixel columns
  signal s_bt, s_bb : unsigned(8 downto 0) := (others => '0');        -- border, pixel rows

  -- tracking (aligned with stage M)
  signal s_cell_x   : unsigned(5 downto 0) := (others => '0');
  signal s_cell_xh  : unsigned(6 downto 0) := (others => '0');
  signal s_pcol     : unsigned(9 downto 0) := (others => '0');   -- pixel column
  signal s_vxo      : unsigned(10 downto 0) := (others => '0');  -- its origin, virtual units
  signal s_prow     : unsigned(8 downto 0) := (others => '0');   -- pixel row being sampled
  signal s_dprow    : unsigned(8 downto 0) := (others => '0');   -- pixel row on display
  signal s_vy       : unsigned(19 downto 0) := (others => '0');  -- virtual y, Q.8
  signal s_vyl      : unsigned(13 downto 0) := (others => '0');  -- virtual y in pixel row, Q.8
  signal s_row_new  : std_logic := '1';                          -- sample line
  signal s_crow_new : std_logic := '1';                          -- first sample line of a cell row
  signal s_abase_w  : unsigned(10 downto 0) := (others => '0');  -- attribute row base, sampling
  signal s_abase_r  : unsigned(10 downto 0) := (others => '0');  -- attribute row base, display
  signal s_at_ra    : unsigned(10 downto 0) := (others => '0');  -- attribute read address
  signal s_line_act : std_logic := '0';
  signal s_act_row  : unsigned(10 downto 0) := (others => '0');
  signal s_row0     : std_logic := '1';
  signal s_saw_act  : std_logic := '0';
  signal s_fparity  : std_logic := '0';
  signal s_fcount   : unsigned(9 downto 0) := (others => '0');
  signal s_acc_y, s_acc_cb, s_acc_cr : unsigned(13 downto 0) := (others => '0');

  -- tape-loading border stripes
  signal s_lfsr    : unsigned(15 downto 0) := x"ACE1";
  signal s_ld_cnt  : unsigned(14 downto 0) := (others => '0');
  signal s_ld_lm   : unsigned(14 downto 0) := to_unsigned(8960, 15);
  signal s_ld_tog  : std_logic := '0';
  signal s_ld_bit  : std_logic := '0';
  signal s_ld_col  : unsigned(2 downto 0) := "010";

  -- oscillator source
  signal o_pa, o_pb, o_pc, o_pd : unsigned(9 downto 0) := (others => '0');
  signal o_y, o_cb, o_cr : unsigned(9 downto 0) := to_unsigned(512, 10);

  -- colour pipeline P1..P8
  signal p1_v, p2_v, p3_v, p4_v, p5_v, p6_v, p7_v : std_logic := '0';
  signal p1_first, p2_first, p3_first, p4_first, p5_first, p6_first, p7_first : std_logic := '0';
  signal p1_col, p2_col, p3_col, p4_col, p5_col, p6_col, p7_col : unsigned(9 downto 0) := (others => '0');
  signal p1_ab, p2_ab, p3_ab, p4_ab, p5_ab, p6_ab, p7_ab : unsigned(10 downto 0) := (others => '0');
  signal p1_row : unsigned(7 downto 0) := (others => '0');
  signal p2_rl, p3_rl, p4_rl : unsigned(2 downto 0) := (others => '0');
  signal p2_yl : unsigned(9 downto 0) := (others => '0');
  signal p2_cb, p2_cr : signed(8 downto 0) := (others => '0');   -- chroma / 4 (narrow multiplier operands)
  signal p2_h, p3_h, p4_h : unsigned(15 downto 0) := (others => '0');
  signal p3_yp : unsigned(16 downto 0) := (others => '0');
  signal p3_cbp, p3_crp : signed(16 downto 0) := (others => '0');
  signal p4_yl, p5_yl, p6_yl : unsigned(9 downto 0) := (others => '0');
  signal p4_cb, p4_cr, p5_cb, p5_cr : signed(10 downto 0) := (others => '0');
  signal p5_sd : signed(5 downto 0) := (others => '0');
  signal p5_ra, p5_ga, p5_gb, p5_ba : signed(12 downto 0) := (others => '0');
  signal p6_rc, p6_gc, p6_bc : signed(12 downto 0) := (others => '0');
  signal p6_dth : signed(10 downto 0) := (others => '0');
  signal p7_r, p7_g, p7_b : signed(13 downto 0) := (others => '0');
  signal p7_thr, p7_thb : signed(13 downto 0) := (others => '0');
  signal q_v, q_hb, q_first : std_logic := '0';
  signal q_idx : unsigned(2 downto 0) := (others => '0');
  signal q_col : unsigned(9 downto 0) := (others => '0');
  signal q_ab  : unsigned(10 downto 0) := (others => '0');

  -- line buffer: one 3-bit colour per pixel column
  type t_lb is array(0 to 1023) of unsigned(3 downto 0);
  signal s_lb    : t_lb := (others => (others => '0'));
  signal s_lb_we : std_logic := '0';
  signal s_lb_wa : unsigned(9 downto 0) := (others => '0');
  signal s_lb_wd : unsigned(3 downto 0) := (others => '0');
  signal s_lb_q  : unsigned(3 downto 0) := (others => '0');
  attribute no_rw_check : boolean;
  attribute no_rw_check of s_lb : signal is true;

  -- per-cell-column statistics: 8 colour counts + bright-source count, 7 bits each
  type t_stat is array(0 to 127) of std_logic_vector(63 downto 0);
  signal s_stat  : t_stat := (others => (others => '0'));
  signal st_ra   : unsigned(6 downto 0) := (others => '0');
  signal st_q    : std_logic_vector(63 downto 0) := (others => '0');
  signal st_qq   : std_logic_vector(63 downto 0) := (others => '0');
  signal st_we   : std_logic := '0';
  signal st_wa   : unsigned(6 downto 0) := (others => '0');
  signal st_wd   : std_logic_vector(63 downto 0) := (others => '0');
  attribute no_rw_check of s_stat : signal is true;

  type t_lc  is array(0 to 8) of unsigned(3 downto 0);
  type t_sum is array(0 to 8) of unsigned(6 downto 0);
  signal s_lc       : t_lc := (others => (others => '0'));
  signal s_lc_col   : unsigned(6 downto 0) := (others => '0');
  signal s_lc_ab    : unsigned(10 downto 0) := (others => '0');
  signal s_lc_first : std_logic := '0';
  signal s_lc_pend  : std_logic := '0';
  signal f_v, f_first : std_logic := '0';
  signal f_lc    : t_lc := (others => (others => '0'));
  signal f_col   : unsigned(6 downto 0) := (others => '0');
  signal f_ab    : unsigned(10 downto 0) := (others => '0');
  signal g1_v    : std_logic := '0';
  signal g1_col  : unsigned(6 downto 0) := (others => '0');
  signal g1_ab   : unsigned(10 downto 0) := (others => '0');
  signal st_sum  : t_sum := (others => (others => '0'));

  -- end-of-line flush for a partial last cell
  signal s_eol_sr : std_logic_vector(27 downto 0) := (others => '0');
  signal s_eol    : std_logic := '0';

  -- top-two scanner
  type t_cnt8 is array(0 to 7) of unsigned(6 downto 0);
  signal sc_cnt  : t_cnt8 := (others => (others => '0'));
  signal sc_hb   : unsigned(6 downto 0) := (others => '0');
  signal sc_lit  : unsigned(6 downto 0) := (others => '0');
  signal sc_i    : unsigned(2 downto 0) := (others => '0');
  signal sc_run, sc_fin : std_logic := '0';
  signal sc_b1c, sc_b2c : unsigned(6 downto 0) := (others => '0');
  signal sc_b1i, sc_b2i : unsigned(2 downto 0) := (others => '0');
  signal sc_addr : unsigned(10 downto 0) := (others => '0');

  -- attribute map, two banks: bit 6 bright, 5:3 second colour, 2:0 first colour
  type t_attr is array(0 to 2047) of unsigned(7 downto 0);
  signal s_attr_a : t_attr := (others => (others => '0'));
  signal s_attr_b : t_attr := (others => (others => '0'));
  signal at_we   : std_logic := '0';
  signal at_wa   : unsigned(10 downto 0) := (others => '0');
  signal at_wd   : unsigned(7 downto 0) := (others => '0');
  signal ata_q, atb_q : unsigned(7 downto 0) := (others => '0');
  attribute no_rw_check of s_attr_a : signal is true;
  attribute no_rw_check of s_attr_b : signal is true;

  -- display path
  signal d3_bord, d4_bord, d5_bord : std_logic := '0';
  signal d4_px   : unsigned(2 downto 0) := (others => '0');
  signal d4_at   : unsigned(7 downto 0) := (others => '0');
  signal d5_idx  : unsigned(2 downto 0) := (others => '0');
  signal d5_br   : std_logic := '0';
  signal d6_i    : unsigned(3 downto 0) := (others => '0');
  signal pal_y, pal_u, pal_v : unsigned(9 downto 0) := to_unsigned(512, 10);
  signal e_y, e_u, e_v       : unsigned(9 downto 0) := to_unsigned(512, 10);
  signal sp_y, sp_u, sp_v    : unsigned(10 downto 0) := (others => '0');
  signal spp_y, spp_u, spp_v : unsigned(10 downto 0) := (others => '0');
  signal fl_y, fl_u, fl_v    : unsigned(11 downto 0) := (others => '0');
  signal s_out_y : unsigned(9 downto 0) := to_unsigned(64, 10);
  signal s_out_u, s_out_v : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

  s_par_odd <= s_lpar xor s_pvote(3);
  s_swap    <= (not s_par_odd) when C_UV_SWAP else s_par_odd;

  -- ==========================================================================
  -- Controls
  -- ==========================================================================
  p_ctl : process(clk)
    variable v_r0, v_r1, v_r4, v_r5, v_r7 : unsigned(9 downto 0);
    variable v_len : unsigned(14 downto 0);
  begin
    if rising_edge(clk) then
      v_r0 := unsigned(registers_in(0));
      v_r1 := unsigned(registers_in(1));
      v_r4 := unsigned(registers_in(4));
      v_r5 := unsigned(registers_in(5));
      v_r7 := unsigned(registers_in(7));

      -- K1 Size: 5 labels.  The firmware loads a labelled default as the raw
      -- label INDEX, not a 0..1023 position: treat v < 5 as one (as c64).
      if    v_r0 < 5   then s_scode <= v_r0(2 downto 0);
      elsif v_r0 < 205 then s_scode <= "000";
      elsif v_r0 < 410 then s_scode <= "001";
      elsif v_r0 < 615 then s_scode <= "010";
      elsif v_r0 < 820 then s_scode <= "011";
      else                  s_scode <= "100";
      end if;

      -- K2 Pattern: 4 labels
      if v_r1 < 4 then s_pat <= v_r1(1 downto 0);
      else             s_pat <= v_r1(9 downto 8);
      end if;

      -- K5 Hue: 6 labels (channel orders)
      if    v_r4 < 6   then s_hue <= v_r4(2 downto 0);
      elsif v_r4 < 171 then s_hue <= "000";
      elsif v_r4 < 342 then s_hue <= "001";
      elsif v_r4 < 512 then s_hue <= "010";
      elsif v_r4 < 683 then s_hue <= "011";
      elsif v_r4 < 854 then s_hue <= "100";
      else                  s_hue <= "101";
      end if;

      s_clash   <= registers_in(6)(0);
      s_auto    <= registers_in(6)(1);
      s_night   <= registers_in(6)(2);
      s_bord_on <= registers_in(6)(3);
      s_osc_on  <= registers_in(6)(4);

      -- Resolution scaling steps (constant within a mode)
      s_xs <= f_vstep_x(registers_in(8)(3 downto 0));
      s_ys <= f_vstep_y(registers_in(8)(3 downto 0));
      if s_xs = 4 then s_sd <= '1'; else s_sd <= '0'; end if;

      -- Pixel size (virtual units), attribute-map stride (cell columns per
      -- row: 60 at the smallest size so 34 rows fit 2048 entries), and the
      -- Load border in pixel columns / rows (a centred 4:3 window, 3/4 of
      -- the height: 1080 x 810 virtual units).
      case s_scode is
        when "000" =>
          s_size <= to_unsigned(4, 5);  s_stride <= to_unsigned(60, 7);
          s_bt <= to_unsigned(34, 9);   s_bb <= to_unsigned(236, 9);
          if s_sd = '1' then s_bl <= to_unsigned(45, 10);  s_br <= to_unsigned(315, 10);
          else               s_bl <= to_unsigned(105, 10); s_br <= to_unsigned(375, 10);
          end if;
        when "010" =>
          s_size <= to_unsigned(8, 5);  s_stride <= to_unsigned(64, 7);
          s_bt <= to_unsigned(17, 9);   s_bb <= to_unsigned(118, 9);
          if s_sd = '1' then s_bl <= to_unsigned(22, 10);  s_br <= to_unsigned(158, 10);
          else               s_bl <= to_unsigned(52, 10);  s_br <= to_unsigned(188, 10);
          end if;
        when "011" =>
          s_size <= to_unsigned(12, 5); s_stride <= to_unsigned(64, 7);
          s_bt <= to_unsigned(11, 9);   s_bb <= to_unsigned(79, 9);
          if s_sd = '1' then s_bl <= to_unsigned(15, 10);  s_br <= to_unsigned(105, 10);
          else               s_bl <= to_unsigned(35, 10);  s_br <= to_unsigned(125, 10);
          end if;
        when "100" =>
          s_size <= to_unsigned(16, 5); s_stride <= to_unsigned(64, 7);
          s_bt <= to_unsigned(8, 9);    s_bb <= to_unsigned(59, 9);
          if s_sd = '1' then s_bl <= to_unsigned(11, 10);  s_br <= to_unsigned(79, 10);
          else               s_bl <= to_unsigned(26, 10);  s_br <= to_unsigned(94, 10);
          end if;
        when others =>
          s_size <= to_unsigned(6, 5);  s_stride <= to_unsigned(64, 7);
          s_bt <= to_unsigned(22, 9);   s_bb <= to_unsigned(158, 9);
          if s_sd = '1' then s_bl <= to_unsigned(30, 10);  s_br <= to_unsigned(210, 10);
          else               s_bl <= to_unsigned(70, 10);  s_br <= to_unsigned(250, 10);
          end if;
      end case;

      -- Average the largest power of 2 (max 16) that fits the narrowest
      -- pixel of this mode: n fit when 2 * size >= n * x step.
      if    (s_size & '0') >= shift_left(resize(s_xs, 7), 4) then
        s_acc_lim <= to_unsigned(16, 6); s_h_shift <= "100";
      elsif (s_size & '0') >= shift_left(resize(s_xs, 7), 3) then
        s_acc_lim <= to_unsigned(8, 6);  s_h_shift <= "011";
      elsif (s_size & '0') >= shift_left(resize(s_xs, 7), 2) then
        s_acc_lim <= to_unsigned(4, 6);  s_h_shift <= "010";
      elsif (s_size & '0') >= shift_left(resize(s_xs, 7), 1) then
        s_acc_lim <= to_unsigned(2, 6);  s_h_shift <= "001";
      else
        s_acc_lim <= to_unsigned(1, 6);  s_h_shift <= "000";
      end if;
      s_hth <= resize(s_size & '0', 7) - resize(s_xs, 7);

      -- K6 Camera: gain 0 .. 1.5x (64 = 1x).  K4 Colour: chroma gain 0 .. 4x
      -- on top of it (64 = 1x).
      s_g6  <= resize(v_r5(9 downto 3), 7) - resize(v_r5(9 downto 5), 7);
      s_gc  <= unsigned(registers_in(3)(9 downto 2));
      s_gcp <= s_g6 * s_gc;
      s_gcc <= s_gcp(14 downto 8);

      -- P12 Dither depth: amp 40 .. 255, then x 27/16 -> the +-403-code swing
      -- of the 876-code luma range at 100 %.
      s_k27   <= shift_left(resize(v_r7, 15), 5) - shift_left(resize(v_r7, 15), 2) - resize(v_r7, 15);
      s_amp   <= to_unsigned(40, 8) + s_k27(14 downto 7);
      s_amp27 <= shift_left(resize(s_amp, 13), 5) - shift_left(resize(s_amp, 13), 2) - resize(s_amp, 13);
      s_amps  <= s_amp27(12 downto 4);

      -- K3 Level: channel threshold, 950 - k (mid-knob = half scale).  Night
      -- switches blue on 220 codes earlier.
      s_thr <= to_signed(950, 12) - signed(resize(unsigned(registers_in(2)), 12));
      if s_night = '1' then s_thrb <= s_thr - to_signed(220, 12);
      else                  s_thrb <= s_thr;
      end if;

      -- Loading stripes: next stripe length less one line step (Q.8 virtual
      -- lines).  Pilot tone = even 36-line bars; data = 14 / 28 at random.
      if s_fcount(7) = '0' then  v_len := to_unsigned(36 * 256, 15);
      elsif s_ld_bit = '1' then  v_len := to_unsigned(28 * 256, 15);
      else                       v_len := to_unsigned(14 * 256, 15);
      end if;
      s_ld_lm <= v_len - resize(s_ys, 15);
      if s_fcount(7) = '0' then
        if s_ld_tog = '1' then s_ld_col <= "101"; else s_ld_col <= "010"; end if;  -- cyan / red
      else
        if s_ld_tog = '1' then s_ld_col <= "110"; else s_ld_col <= "001"; end if;  -- yellow / blue
      end if;
      s_lfsr <= s_lfsr(14 downto 0) & (s_lfsr(15) xor s_lfsr(13) xor s_lfsr(12) xor s_lfsr(10));
    end if;
  end process p_ctl;

  -- ==========================================================================
  -- Input: sync delay line, raw register (R), hsync->avid parity, source mux
  -- (M).  Everything downstream is aligned with stage M.
  -- ==========================================================================
  p_in : process(clk)
  begin
    if rising_edge(clk) then
      s_avid_sr(0)  <= data_in.avid;
      s_hsync_sr(0) <= data_in.hsync_n;
      s_vsync_sr(0) <= data_in.vsync_n;
      s_field_sr(0) <= data_in.field_n;
      for i in 1 to C_LATENCY - 1 loop
        s_avid_sr(i)  <= s_avid_sr(i - 1);
        s_hsync_sr(i) <= s_hsync_sr(i - 1);
        s_vsync_sr(i) <= s_vsync_sr(i - 1);
        s_field_sr(i) <= s_field_sr(i - 1);
      end loop;
      r_y <= unsigned(data_in.y);
      r_u <= unsigned(data_in.u);
      r_v <= unsigned(data_in.v);

      -- Parity of the hsync -> first-active-pixel distance, per line, and a
      -- saturating vote for its usual value.
      s_dhs <= data_in.hsync_n;
      if data_in.hsync_n = '0' and s_dhs = '1' then s_ptog <= '0';
      else                                          s_ptog <= not s_ptog;
      end if;
      if data_in.avid = '1' and s_avid_sr(0) = '0' then
        s_lpar <= s_ptog;
        if s_ptog = '1' then
          if s_pvote /= 15 then s_pvote <= s_pvote + 1; end if;
        else
          if s_pvote /= 0 then s_pvote <= s_pvote - 1; end if;
        end if;
      end if;

      -- Stage M: Video or Osc, chroma to BT.601 labels.
      m_avid <= s_avid_sr(0);
      m_hs   <= s_hsync_sr(0);
      m_vs   <= s_vsync_sr(0);
      m_fld  <= s_field_sr(0);
      if s_osc_on = '1' then
        m_y  <= o_y;
        m_cb <= o_cb;
        m_cr <= o_cr;
      else
        m_y <= r_y;
        if s_swap = '1' then m_cb <= r_v; m_cr <= r_u;
        else                 m_cb <= r_u; m_cr <= r_v;
        end if;
      end if;
    end if;
  end process p_in;

  -- ==========================================================================
  -- Oscillator source (S11): drifting triangle lattices in virtual
  -- coordinates, so it is the same picture in every video mode.
  -- ==========================================================================
  p_osc : process(clk)
    variable v_x  : unsigned(9 downto 0);
    variable v_yy : unsigned(9 downto 0);
    variable v_ta, v_tb, v_tc, v_td : unsigned(8 downto 0);
  begin
    if rising_edge(clk) then
      v_x  := s_vxo(10 downto 1);
      v_yy := s_vy(18 downto 9);
      o_pa <= v_x + shift_right(v_yy, 1) + shift_left(s_fcount, 1);
      o_pb <= shift_left(v_yy, 1) - v_x - s_fcount;
      o_pc <= shift_left(v_x, 1) + v_yy + shift_right(s_fcount, 1);
      o_pd <= v_yy - shift_right(v_x, 1) + s_fcount;
      v_ta := f_tri(o_pa);
      v_tb := f_tri(o_pb);
      v_tc := f_tri(o_pc);
      v_td := f_tri(o_pd);
      o_y  <= to_unsigned(64, 10) + resize(v_ta, 10) + resize(v_tb(8 downto 1), 10);
      o_cb <= to_unsigned(128, 10) + resize(v_tc, 10) + resize(v_tc(8 downto 1), 10);
      o_cr <= to_unsigned(128, 10) + resize(v_td, 10) + resize(v_td(8 downto 1), 10);
    end if;
  end process p_osc;

  -- ==========================================================================
  -- Tracking: pixel cells, rows, sampling accumulators, attribute row bases,
  -- loading stripes.  Counters hold the coordinates of the pixel in stage M.
  -- ==========================================================================
  p_trk : process(clk)
    variable v_end : boolean;
  begin
    if rising_edge(clk) then
      s_phs <= m_hs;
      s_pvs <= m_vs;
      v_end := false;

      if m_avid = '1' then
        s_line_act <= '1';
        s_saw_act  <= '1';
        -- virtual x within the pixel (half units): this input pixel ends
        -- its cell when the next would start at or past the size
        if s_cell_xh >= s_hth then
          s_cell_x  <= (others => '0');
          s_cell_xh <= s_cell_xh - s_hth;
          v_end := true;
          s_pcol <= s_pcol + 1;
          s_vxo  <= s_vxo + resize(s_size, 11);
          if s_pcol(2 downto 0) = "111" then
            s_at_ra <= s_at_ra + 1;
          end if;
        else
          s_cell_x  <= s_cell_x + 1;
          s_cell_xh <= s_cell_xh + resize(s_xs, 7);
        end if;

        -- sample lines: sum the first acc_lim (power of 2) input pixels
        if s_row_new = '1' then
          if s_cell_x = 0 then
            s_acc_y  <= resize(m_y, 14);
            s_acc_cb <= resize(m_cb, 14);
            s_acc_cr <= resize(m_cr, 14);
          elsif s_cell_x < s_acc_lim then
            s_acc_y  <= s_acc_y + resize(m_y, 14);
            s_acc_cb <= s_acc_cb + resize(m_cb, 14);
            s_acc_cr <= s_acc_cr + resize(m_cr, 14);
          end if;
        end if;
      end if;

      if m_hs = '0' and s_phs = '1' then
        s_cell_x  <= (others => '0');
        s_cell_xh <= (others => '0');
        s_pcol    <= (others => '0');
        s_vxo     <= (others => '0');
        s_at_ra   <= s_abase_r;
        -- Active lines only advance the row phase (interlace-safe).  The
        -- line buffer is filled DURING a sample line, so the next line
        -- shows the row this line sampled: the display row / attribute base
        -- are this line's sampling values.
        if s_line_act = '1' then
          s_act_row <= s_act_row + 1;
          s_row0    <= '0';
          s_vy      <= s_vy + resize(s_ys, 20);
          s_vyl     <= s_vyl + resize(s_ys, 14);
          s_row_new <= '0';
          if s_row_new = '1' then s_crow_new <= '0'; end if;
          s_dprow   <= s_prow;
          s_abase_r <= s_abase_w;
          s_at_ra   <= s_abase_w;
          -- loading stripes, in virtual lines
          if s_ld_cnt < resize(s_ys, 15) then
            s_ld_cnt <= s_ld_cnt + s_ld_lm;
            s_ld_tog <= not s_ld_tog;
            s_ld_bit <= s_lfsr(0);
          else
            s_ld_cnt <= s_ld_cnt - resize(s_ys, 15);
          end if;
        end if;
        s_line_act <= '0';
      elsif s_line_act = '0' and m_avid = '0'
            and s_vyl >= (s_size & "00000000") then
        -- Pixel-row wrap, one row per blanking clock (a field line can
        -- cross several rows at SD).
        s_vyl     <= s_vyl - resize(s_size & "00000000", 14);
        s_prow    <= s_prow + 1;
        s_row_new <= '1';
        if s_prow(2 downto 0) = "111" then
          s_crow_new <= '1';
          s_abase_w  <= s_abase_w + resize(s_stride, 11);
        end if;
      end if;

      if m_vs = '0' and s_pvs = '1' then
        s_cell_x   <= (others => '0');
        s_cell_xh  <= (others => '0');
        s_pcol     <= (others => '0');
        s_vxo      <= (others => '0');
        s_prow     <= (others => '0');
        s_dprow    <= (others => '0');
        s_abase_w  <= (others => '0');
        s_abase_r  <= (others => '0');
        s_at_ra    <= (others => '0');
        s_act_row  <= (others => '0');
        s_row0     <= '1';
        s_line_act <= '0';
        s_row_new  <= '1';
        s_crow_new <= '1';
        -- the bottom field starts half a field step down (inert on
        -- hardware, whose core ties field_n high)
        if m_fld = '0' then
          s_vy  <= resize(s_ys(11 downto 1), 20);
          s_vyl <= resize(s_ys(11 downto 1), 14);
        else
          s_vy  <= (others => '0');
          s_vyl <= (others => '0');
        end if;
        -- once per field, on the first vsync edge after active video
        -- (analog vsync is serrated): swap attribute banks, roll the pilot
        -- stripes by 9 virtual lines
        if s_saw_act = '1' then
          s_saw_act <= '0';
          s_fparity <= not s_fparity;
          s_fcount  <= s_fcount + 1;
          if s_ld_cnt >= 2304 then
            s_ld_cnt <= s_ld_cnt - 2304;
          end if;
        end if;
      end if;

      -- sample strobe: the pixel cell that just ended on a sample line
      if v_end and s_row_new = '1' then
        p1_v     <= '1';
        p1_col   <= s_pcol;
        p1_row   <= s_prow(7 downto 0);
        p1_first <= s_crow_new;
        p1_ab    <= s_abase_w;
      else
        p1_v <= '0';
      end if;
    end if;
  end process p_trk;

  -- ==========================================================================
  -- Colour pipeline: P2 average / offsets, P3 gains, P4 clamp, P5 / P6
  -- YCbCr -> RGB chroma terms and the dither offset, P7 channel sums and
  -- thresholds, P8 one bit per channel.
  -- ==========================================================================
  p_col : process(clk)
    variable v_y, v_cb, v_cr : unsigned(9 downto 0);
    variable v_key, v_h : unsigned(15 downto 0);
    variable v_yq : unsigned(10 downto 0);
    variable v_cq : signed(14 downto 0);
    variable v_cs : signed(10 downto 0);
    variable v_d  : unsigned(3 downto 0);
    variable v_x2, v_y2, v_s2 : unsigned(1 downto 0);
    variable v_dp : signed(15 downto 0);
    variable v_d2 : unsigned(5 downto 0);
    variable v_g, v_r, v_b : std_logic;
  begin
    if rising_edge(clk) then
      -- ---- P2: average, black / neutral offsets, hash round 1
      v_y  := resize(s_acc_y  srl to_integer(s_h_shift), 10);
      v_cb := resize(s_acc_cb srl to_integer(s_h_shift), 10);
      v_cr := resize(s_acc_cr srl to_integer(s_h_shift), 10);
      if v_y > 64 then p2_yl <= v_y - 64; else p2_yl <= (others => '0'); end if;
      v_cs  := signed(resize(v_cb, 11)) - to_signed(512, 11);
      p2_cb <= v_cs(10 downto 2);
      v_cs  := signed(resize(v_cr, 11)) - to_signed(512, 11);
      p2_cr <= v_cs(10 downto 2);
      v_key := p1_col(7 downto 0) & p1_row;
      p2_h  <= v_key + shift_left(v_key, 2);
      p2_v <= p1_v; p2_col <= p1_col; p2_rl <= p1_row(2 downto 0);
      p2_first <= p1_first; p2_ab <= p1_ab;

      -- ---- P3: gain products, hash round 2
      p3_yp  <= p2_yl * s_g6;
      p3_cbp <= p2_cb * signed('0' & s_gcc);
      p3_crp <= p2_cr * signed('0' & s_gcc);
      v_h   := p2_h xor shift_right(p2_h, 7);
      p3_h  <= v_h + shift_left(v_h, 4);
      p3_v <= p2_v; p3_col <= p2_col; p3_rl <= p2_rl;
      p3_first <= p2_first; p3_ab <= p2_ab;

      -- ---- P4: scale and clamp, hash round 3
      v_yq := p3_yp(16 downto 6);
      if v_yq > 1023 then p4_yl <= to_unsigned(1023, 10);
      else                p4_yl <= v_yq(9 downto 0);
      end if;
      v_cq := p3_cbp(16 downto 2);
      if    v_cq > 1023  then p4_cb <= to_signed(1023, 11);
      elsif v_cq < -1023 then p4_cb <= to_signed(-1023, 11);
      else                    p4_cb <= v_cq(10 downto 0);
      end if;
      v_cq := p3_crp(16 downto 2);
      if    v_cq > 1023  then p4_cr <= to_signed(1023, 11);
      elsif v_cq < -1023 then p4_cr <= to_signed(-1023, 11);
      else                    p4_cr <= v_cq(10 downto 0);
      end if;
      v_h  := p3_h xor shift_right(p3_h, 5);
      p4_h <= v_h + shift_left(v_h, 3);
      p4_v <= p3_v; p4_col <= p3_col; p4_rl <= p3_rl;
      p4_first <= p3_first; p4_ab <= p3_ab;

      -- ---- P5: chroma terms (a), dither threshold of this pixel
      p5_ra <= resize(p4_cr, 13) + resize(shift_right(p4_cr, 2), 13);
      p5_ga <= resize(shift_right(p4_cb, 2), 13) + resize(shift_right(p4_cb, 3), 13);
      p5_gb <= resize(shift_right(p4_cr, 1), 13) + resize(shift_right(p4_cr, 2), 13);
      p5_ba <= resize(p4_cb, 13) + resize(shift_right(p4_cb, 1), 13);
      v_x2 := p4_col(1 downto 0);
      v_y2 := p4_rl(1 downto 0);
      v_s2 := v_x2 + v_y2;
      case s_pat is
        when "00" =>     -- Bayer
          v_d := to_unsigned(C_BAYER(to_integer(v_y2 & v_x2)), 4);
        when "01" =>     -- Streak: rows fill first (horizontal dashes)
          v_d := v_y2(0) & v_y2(1) & v_x2(0) & (v_x2(1) xor p4_rl(2));
        when "10" =>     -- Hatch: diagonals fill first
          v_d := v_s2(0) & v_s2(1) & v_y2(0) & v_y2(1);
        when others =>   -- Stipple: hashed thresholds
          v_h := p4_h xor shift_right(p4_h, 8);
          v_d := v_h(7 downto 4);
      end case;
      v_d2  := '0' & v_d & '0';
      p5_sd <= signed(v_d2) - to_signed(15, 6);
      p5_yl <= p4_yl; p5_cb <= p4_cb; p5_cr <= p4_cr;
      p5_v <= p4_v; p5_col <= p4_col; p5_first <= p4_first; p5_ab <= p4_ab;

      -- ---- P6: chroma terms (b): R = Y + 1.375 Cr, G = Y - 0.375 Cb -
      -- 0.75 Cr, B = Y + 1.75 Cb; dither offset = (2d - 15) * depth / 16
      p6_rc <= p5_ra + resize(shift_right(p5_cr, 3), 13);
      p6_gc <= p5_ga + p5_gb;
      p6_bc <= p5_ba + resize(shift_right(p5_cb, 2), 13);
      v_dp   := p5_sd * signed('0' & s_amps);
      p6_dth <= v_dp(14 downto 4);
      p6_yl <= p5_yl;
      p6_v <= p5_v; p6_col <= p5_col; p6_first <= p5_first; p6_ab <= p5_ab;

      -- ---- P7: channel values, per-pixel thresholds
      p7_r <= signed(resize(p6_yl, 14)) + resize(p6_rc, 14);
      p7_g <= signed(resize(p6_yl, 14)) - resize(p6_gc, 14);
      p7_b <= signed(resize(p6_yl, 14)) + resize(p6_bc, 14);
      p7_thr <= resize(s_thr, 14) - resize(p6_dth, 14);
      p7_thb <= resize(s_thrb, 14) - resize(p6_dth, 14);
      p7_v <= p6_v; p7_col <= p6_col; p7_first <= p6_first; p7_ab <= p6_ab;

      -- ---- P8: one bit per channel; Night turns white into yellow
      if p7_g > p7_thr then v_g := '1'; else v_g := '0'; end if;
      if p7_r > p7_thr then v_r := '1'; else v_r := '0'; end if;
      if p7_b > p7_thb then v_b := '1'; else v_b := '0'; end if;
      if s_night = '1' and v_g = '1' and v_r = '1' then v_b := '0'; end if;
      q_idx <= v_g & v_r & v_b;
      if p7_r > 580 or p7_g > 580 or p7_b > 580 then q_hb <= '1'; else q_hb <= '0'; end if;
      q_v <= p7_v; q_col <= p7_col; q_first <= p7_first; q_ab <= p7_ab;

      -- line-buffer write
      s_lb_we <= q_v;
      s_lb_wa <= q_col;
      s_lb_wd <= '0' & q_idx;
    end if;
  end process p_col;

  -- ==========================================================================
  -- Cell statistics: count this line's eight pixels of a cell in registers,
  -- then add them to the cell column's running counts (pipelined RMW: the
  -- read address always sits one cell ahead of the write), then pick the two
  -- most frequent colours and write the attribute.
  -- ==========================================================================
  p_stat : process(clk)
    variable v_lc   : t_lc;
    variable v_fire : boolean;
    variable v_c    : unsigned(6 downto 0);
    variable v_b2   : unsigned(2 downto 0);
    variable v_br   : std_logic;
  begin
    if rising_edge(clk) then
      -- end of line, 27 clocks after stage M's last pixel: flush a partial cell
      s_eol_sr <= s_eol_sr(26 downto 0) & (s_avid_sr(2) and not s_avid_sr(1));
      s_eol    <= s_eol_sr(24);

      -- ---- local counts
      v_fire := false;
      v_lc   := s_lc;
      f_v    <= '0';
      if q_v = '1' then
        if q_col(2 downto 0) = "000" then
          v_lc := (others => (others => '0'));
        end if;
        for i in 0 to 7 loop
          if to_integer(q_idx) = i then v_lc(i) := v_lc(i) + 1; end if;
        end loop;
        if q_hb = '1' then v_lc(8) := v_lc(8) + 1; end if;
        s_lc       <= v_lc;
        s_lc_col   <= q_col(9 downto 3);
        s_lc_first <= q_first;
        s_lc_ab    <= q_ab;
        if q_col(2 downto 0) = "111" then
          s_lc_pend <= '0';
          f_v     <= '1';
          f_lc    <= v_lc;
          f_col   <= q_col(9 downto 3);
          f_first <= q_first;
          f_ab    <= q_ab;
        else
          s_lc_pend <= '1';
        end if;
      elsif s_eol = '1' and s_lc_pend = '1' then
        s_lc_pend <= '0';
        f_v     <= '1';
        f_lc    <= s_lc;
        f_col   <= s_lc_col;
        f_first <= s_lc_first;
        f_ab    <= s_lc_ab;
      end if;

      -- ---- G1: running counts (restart on a cell row's first sample line)
      st_qq  <= st_q;
      g1_v   <= f_v;
      g1_col <= f_col;
      g1_ab  <= f_ab;
      if f_v = '1' then
        for i in 0 to 8 loop
          if f_first = '1' then
            st_sum(i) <= resize(f_lc(i), 7);
          else
            st_sum(i) <= unsigned(st_qq(i * 7 + 6 downto i * 7)) + resize(f_lc(i), 7);
          end if;
        end loop;
        st_ra <= f_col + 1;
      end if;
      if s_avid_sr(1) = '1' and s_avid_sr(2) = '0' then
        st_ra <= (others => '0');
      end if;

      -- ---- G2: write back; load the scanner
      st_we <= g1_v;
      st_wa <= g1_col;
      for i in 0 to 8 loop
        st_wd(i * 7 + 6 downto i * 7) <= std_logic_vector(st_sum(i));
      end loop;
      st_wd(63) <= '0';

      at_we <= '0';
      if g1_v = '1' then
        for i in 0 to 7 loop
          sc_cnt(i) <= st_sum(i);
        end loop;
        sc_hb   <= st_sum(8);
        sc_i    <= (others => '0');
        sc_run  <= '1';
        sc_fin  <= '0';
        sc_b1c  <= (others => '0');
        sc_b2c  <= (others => '0');
        sc_b1i  <= (others => '0');
        sc_b2i  <= (others => '0');
        sc_lit  <= (others => '0');
        sc_addr <= g1_ab + resize(g1_col, 11);
      elsif sc_run = '1' then
        -- one colour per clock: keep the two largest counts
        v_c := sc_cnt(0);
        for i in 0 to 6 loop
          sc_cnt(i) <= sc_cnt(i + 1);
        end loop;
        if v_c > sc_b1c then
          sc_b2c <= sc_b1c; sc_b2i <= sc_b1i;
          sc_b1c <= v_c;    sc_b1i <= sc_i;
        elsif v_c > sc_b2c then
          sc_b2c <= v_c;    sc_b2i <= sc_i;
        end if;
        if sc_i /= 0 then sc_lit <= sc_lit + v_c; end if;
        if sc_i = 7 then
          sc_run <= '0';
          sc_fin <= '1';
        end if;
        sc_i <= sc_i + 1;
      elsif sc_fin = '1' then
        -- attribute: a one-colour cell repeats its colour; BRIGHT when at
        -- least half the lit pixels came from a bright source (or always)
        sc_fin <= '0';
        if sc_b2c = 0 then v_b2 := sc_b1i; else v_b2 := sc_b2i; end if;
        if s_auto = '0' or (sc_hb & '0') >= ('0' & sc_lit) then v_br := '1'; else v_br := '0'; end if;
        at_we <= '1';
        at_wa <= sc_addr;
        at_wd <= '0' & v_br & v_b2 & sc_b1i;
      end if;
    end if;
  end process p_stat;

  -- ==========================================================================
  -- Block RAMs (1W1R each; every write is for a cell that has already ended,
  -- so no read ever shares its address)
  -- ==========================================================================
  p_lb : process(clk)
  begin
    if rising_edge(clk) then
      if s_lb_we = '1' then
        s_lb(to_integer(s_lb_wa)) <= s_lb_wd;
      end if;
      s_lb_q <= s_lb(to_integer(s_pcol));
    end if;
  end process p_lb;

  p_st : process(clk)
  begin
    if rising_edge(clk) then
      if st_we = '1' then
        s_stat(to_integer(st_wa)) <= st_wd;
      end if;
      st_q <= s_stat(to_integer(st_ra));
    end if;
  end process p_st;

  -- attribute banks: write the bank of this field, read the other
  p_at_a : process(clk)
  begin
    if rising_edge(clk) then
      if at_we = '1' and s_fparity = '1' then
        s_attr_a(to_integer(at_wa)) <= at_wd;
      end if;
      ata_q <= s_attr_a(to_integer(s_at_ra));
    end if;
  end process p_at_a;

  p_at_b : process(clk)
  begin
    if rising_edge(clk) then
      if at_we = '1' and s_fparity = '0' then
        s_attr_b(to_integer(at_wa)) <= at_wd;
      end if;
      atb_q <= s_attr_b(to_integer(s_at_ra));
    end if;
  end process p_at_b;

  -- ==========================================================================
  -- Display path
  -- ==========================================================================
  p_disp : process(clk)
    variable v_a1, v_a2, v_px, v_idx : unsigned(2 downto 0);
    variable v_brt : std_logic;
    variable v_r, v_g, v_b : std_logic;
    variable v_i : integer range 0 to 15;
  begin
    if rising_edge(clk) then
      -- stage 3 (beside the RAM reads): Load border
      if s_bord_on = '1' and (s_pcol < s_bl or s_pcol >= s_br
                              or s_dprow < s_bt or s_dprow >= s_bb) then
        d3_bord <= '1';
      else
        d3_bord <= '0';
      end if;

      -- stage 4: fabric registers after the RAMs
      d4_px <= s_lb_q(2 downto 0);
      if s_fparity = '0' then d4_at <= ata_q; else d4_at <= atb_q; end if;
      d4_bord <= d3_bord;

      -- stage 5: the nearer of the cell's two colours (G, R, B weighted 4 /
      -- 2 / 1: the xor read as a number), or the free colour with Clash off
      v_px := d4_px;
      v_a1 := d4_at(2 downto 0);
      v_a2 := d4_at(5 downto 3);
      if s_clash = '0' then
        v_idx := v_px;
      elsif (v_px xor v_a1) < (v_px xor v_a2) then
        v_idx := v_a1;
      else
        v_idx := v_a2;
      end if;
      d5_idx  <= v_idx;
      d5_br   <= d4_at(6);
      d5_bord <= d4_bord;

      -- stage 6: border stripes (never bright, as on the machine), channel
      -- order (K5)
      v_idx := d5_idx;
      v_brt := d5_br;
      if d5_bord = '1' then
        v_idx := s_ld_col;
        v_brt := '0';
      end if;
      v_g := v_idx(2); v_r := v_idx(1); v_b := v_idx(0);
      case s_hue is
        when "001"  => d6_i <= v_brt & v_b & v_g & v_r;   -- GBR
        when "010"  => d6_i <= v_brt & v_r & v_b & v_g;   -- BRG
        when "011"  => d6_i <= v_brt & v_b & v_r & v_g;   -- RBG
        when "100"  => d6_i <= v_brt & v_g & v_b & v_r;   -- BGR
        when "101"  => d6_i <= v_brt & v_r & v_g & v_b;   -- GRB
        when others => d6_i <= v_brt & v_g & v_r & v_b;   -- RGB
      end case;

      -- stage 7: palette, chroma to the hardware's labels
      v_i := to_integer(d6_i);
      pal_y <= C_PY(v_i);
      if s_swap = '1' then
        pal_u <= C_PCR(v_i);
        pal_v <= C_PCB(v_i);
      else
        pal_u <= C_PCB(v_i);
        pal_v <= C_PCR(v_i);
      end if;

      -- stages 8..10: [1 2 1] / 4 horizontal smoothing on Y, U and V, built
      -- as two pair sums
      e_y <= pal_y; e_u <= pal_u; e_v <= pal_v;
      sp_y <= resize(pal_y, 11) + resize(e_y, 11);
      sp_u <= resize(pal_u, 11) + resize(e_u, 11);
      sp_v <= resize(pal_v, 11) + resize(e_v, 11);
      spp_y <= sp_y; spp_u <= sp_u; spp_v <= sp_v;
      fl_y <= resize(sp_y, 12) + resize(spp_y, 12);
      fl_u <= resize(sp_u, 12) + resize(spp_u, 12);
      fl_v <= resize(sp_v, 12) + resize(spp_v, 12);

      -- stage 11: blanking gate (latency-aligned avid); the field's first
      -- line would show last field's bottom row, so it is blanked
      if s_avid_sr(C_LATENCY - 2) = '0' or s_row0 = '1' then
        s_out_y <= to_unsigned(64, 10);
        s_out_u <= to_unsigned(512, 10);
        s_out_v <= to_unsigned(512, 10);
      else
        s_out_y <= fl_y(11 downto 2);
        s_out_u <= fl_u(11 downto 2);
        s_out_v <= fl_v(11 downto 2);
      end if;
    end if;
  end process p_disp;

  -- ==========================================================================
  -- Output (+ 1 IO-align register: 11 -> 12 clocks)
  -- ==========================================================================
  s_io_align_in.y <= std_logic_vector(s_out_y);
  s_io_align_in.u <= std_logic_vector(s_out_u);
  s_io_align_in.v <= std_logic_vector(s_out_v);
  s_io_align_in.hsync_n <= s_hsync_sr(C_LATENCY - 1);
  s_io_align_in.vsync_n <= s_vsync_sr(C_LATENCY - 1);
  s_io_align_in.field_n <= s_field_sr(C_LATENCY - 1);
  s_io_align_in.avid    <= s_avid_sr(C_LATENCY - 1);

  p_io_align_pad : process(clk)
  begin
    if rising_edge(clk) then
      s_io_align_pad <= s_io_align_in;
    end if;
  end process p_io_align_pad;

  data_out <= s_io_align_pad;

end architecture speccy;
